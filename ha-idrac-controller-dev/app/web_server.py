# HA-iDRAC/ha-idrac-controller-dev/app/web_server.py
from flask import Flask, render_template, request, redirect, flash, Response
from markupsafe import Markup
import copy
import os
import json
import re
import subprocess
import sys
import tempfile
import threading

try:
    from . import disk_health
except (ImportError, ValueError):
    try:
        from app import disk_health
    except (ImportError, ValueError):
        import importlib.util
        from pathlib import Path
        _dh_path = Path(__file__).parent / "disk_health.py"
        if _dh_path.exists():
            _spec = importlib.util.spec_from_file_location("disk_health", _dh_path)
            disk_health = importlib.util.module_from_spec(_spec)
            _spec.loader.exec_module(disk_health)
        else:
            disk_health = None

log_buffer = sys.modules.get("app.log_buffer")
if log_buffer is None:
    try:
        from . import log_buffer
    except (ImportError, ValueError):
        try:
            from app import log_buffer
        except (ImportError, ValueError):
            import importlib.util
            from pathlib import Path
            _lb_path = Path(__file__).parent / "log_buffer.py"
            if _lb_path.exists():
                _lb_spec = importlib.util.spec_from_file_location("app.log_buffer", _lb_path)
                log_buffer = importlib.util.module_from_spec(_lb_spec)
                sys.modules["app.log_buffer"] = log_buffer
                _lb_spec.loader.exec_module(log_buffer)
            else:
                log_buffer = None
if log_buffer is not None:
    log_buffer.install_logging_handler()

app = Flask(__name__)
app.secret_key = os.urandom(24)

# --- Global paths and locks ---
STATUS_FILE = None
SERVERS_CONFIG_FILE = "/data/servers_config.json"
PID_STATE_FILE = "/data/pid_states.json"
status_lock = None
config_lock = threading.Lock()
global_config = {}
health_check = None
server_manager = None

_SECRET_KEY_SUBSTRINGS = ("pass", "community", "secret", "token")
_MAX_IMPORT_BYTES = 1024 * 1024


def _strip_secrets(obj):
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            k_lower = str(k).lower()
            if any(sub in k_lower for sub in _SECRET_KEY_SUBSTRINGS):
                out[k] = None
            else:
                out[k] = _strip_secrets(v)
        return out
    if isinstance(obj, list):
        return [_strip_secrets(item) for item in obj]
    return obj


def _get_addon_meta():
    name = "HA iDRAC Controller BETA"
    version = "0.1.0-dev"
    cfg_path = os.path.join(os.path.dirname(__file__), "..", "config.yaml")
    if os.path.exists(cfg_path):
        try:
            with open(cfg_path, "r", encoding="utf-8") as f:
                for line in f:
                    m_name = re.match(r'^name:\s*"?([^"#\r\n]+)"?', line.strip())
                    if m_name:
                        name = m_name.group(1).strip().strip('"')
                    m_ver = re.match(r'^version:\s*"?([^"#\r\n]+)"?', line.strip())
                    if m_ver:
                        version = m_ver.group(1).strip().strip('"')
        except OSError:
            pass
    return name, version


def _load_pid_states_for_export():
    states = {}
    target = PID_STATE_FILE
    try:
        from . import main as _m
        if getattr(_m, "PID_STATE_FILE", None):
            target = _m.PID_STATE_FILE
    except Exception:
        try:
            from app import main as _m
            if getattr(_m, "PID_STATE_FILE", None):
                target = _m.PID_STATE_FILE
        except Exception:
            pass
    if target and os.path.exists(target):
        try:
            with open(target, "r", encoding="utf-8") as f:
                loaded = json.load(f)
                if isinstance(loaded, dict):
                    states.update(loaded)
        except (OSError, json.JSONDecodeError):
            pass
    if server_manager is not None:
        for w in getattr(server_manager, "workers", []):
            if hasattr(w, "pid") and hasattr(w.pid, "get_state"):
                states[w.alias] = w.pid.get_state()
    return states


def _validate_server_dict(settings):
    if server_manager is not None:
        server_manager.validate_settings(settings)
        return
    try:
        from .main import ServerManager
        ServerManager.validate_settings(settings)
        return
    except ImportError:
        from app.main import ServerManager
        ServerManager.validate_settings(settings)


def _validate_and_save_imported_pid_state(alias, pid_state):
    if pid_state is None:
        return None
    try:
        from .main import validate_pid_state, save_pid_state
    except ImportError:
        from app.main import validate_pid_state, save_pid_state
    valid = validate_pid_state(pid_state)
    if valid is None:
        print(f"[WARNING] [{alias}] Discarded invalid pid_state during import.", flush=True)
        return None
    if server_manager is None:
        save_pid_state(alias, valid, filepath=PID_STATE_FILE)
    return valid


# --- Helper functions ---
def _to_int(val, default):
    if val is None or val == "":
        return default
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def _to_float(val, default):
    if val is None or val == "":
        return default
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _int_field(form, name, default):
    return _to_int(form.get(name), default)


def _float_field(form, name, default):
    return _to_float(form.get(name), default)


def _parse_poll_interval(val):
    if val is None or (isinstance(val, str) and val.strip() == ""):
        return None
    try:
        return max(5, int(val))
    except (TypeError, ValueError):
        return None


def _parse_on_fan_fault(val):
    if val in ("dell_auto", "raise_fans", "alert_only"):
        return val
    return "dell_auto"


def _parse_min_safe_fan_speed(val):
    try:
        parsed = int(val)
    except (TypeError, ValueError):
        return 20
    return max(5, min(100, parsed))


def _parse_disk_poll_minutes(val):
    if val is None or (isinstance(val, str) and val.strip() == ""):
        return 10
    try:
        minutes = int(val)
        return max(1, min(1440, minutes))
    except (TypeError, ValueError):
        return 10


def _parse_snmp_port(val):
    if val is None or (isinstance(val, str) and val.strip() == ""):
        return 161
    try:
        port = int(val)
        if 1 <= port <= 65535:
            return port
        return 161
    except (TypeError, ValueError):
        return 161


def parse_and_validate_pid_config(form):
    target_val = form.get('target_temp') if form.get('target_temp') is not None else form.get('pid_target_temp')
    target_temp = _to_int(target_val, 50)
    target_temp = max(20, min(90, target_temp))

    min_val = form.get('min_speed') if form.get('min_speed') is not None else form.get('pid_min_speed')
    min_speed = _to_int(min_val, 15)
    min_speed = max(5, min(100, min_speed))

    max_val = form.get('max_speed') if form.get('max_speed') is not None else form.get('pid_max_speed')
    max_speed = _to_int(max_val, 95)
    max_speed = max(5, min(100, max_speed))

    if max_speed < min_speed:
        max_speed = min_speed

    deadband_val = form.get('deadband') if form.get('deadband') is not None else form.get('pid_deadband')
    deadband = _to_float(deadband_val, 0.75)
    if deadband < 0:
        deadband = 0.0

    ti_val = form.get('ti_seconds') if form.get('ti_seconds') is not None else form.get('pid_ti_seconds')
    ti_seconds = _to_float(ti_val, 300.0)
    if ti_seconds <= 0:
        ti_seconds = 300.0

    ramp_down_val = form.get('ramp_down_percent_per_min') if form.get('ramp_down_percent_per_min') is not None else form.get('pid_ramp_down_percent_per_min')
    ramp_down = _to_int(ramp_down_val, 4)
    ramp_down = max(1, min(50, ramp_down))

    return {
        "target_temp": target_temp,
        "min_speed": min_speed,
        "max_speed": max_speed,
        "deadband": deadband,
        "ti_seconds": ti_seconds,
        "ramp_down_percent_per_min": ramp_down,
    }


def load_servers_config():
    with config_lock:
        if not os.path.exists(SERVERS_CONFIG_FILE):
            return []
        try:
            with open(SERVERS_CONFIG_FILE, 'r') as f:
                return json.load(f)
        except (json.JSONDecodeError, IOError):
            return []


def save_servers_config(servers):
    with config_lock:
        try:
            parent = os.path.dirname(SERVERS_CONFIG_FILE) or "."
            os.makedirs(parent, exist_ok=True)
            fd, tmp_path = tempfile.mkstemp(dir=parent, prefix=".servers_config_", suffix=".tmp")
            try:
                with os.fdopen(fd, 'w') as f:
                    json.dump(servers, f, indent=4)
                os.replace(tmp_path, SERVERS_CONFIG_FILE)
            except Exception:
                if os.path.exists(tmp_path):
                    os.unlink(tmp_path)
                raise
            flash("Saved and applied.", "success")
            return True
        except IOError:
            flash("Error: Could not write to config file.", "error")
            return False


def load_all_servers_status():
    if STATUS_FILE and os.path.exists(STATUS_FILE):
        try:
            with open(STATUS_FILE, 'r') as f:
                return json.load(f)
        except (json.JSONDecodeError, IOError):
            pass
    return []


def set_health_check(callback):
    global health_check
    health_check = callback


# --- Routes ---
@app.route('/health')
def health():
    healthy = health_check() if health_check else True
    return ("ok" if healthy else "unhealthy"), (200 if healthy else 503)


@app.route('/')
def index():
    all_statuses = load_all_servers_status()
    all_statuses.sort(key=lambda x: x.get('alias', ''))
    return render_template('index.html', servers=all_statuses)


@app.route('/servers')
def manage_servers():
    servers = load_servers_config()
    return render_template('servers.html', servers=servers, defaults=global_config)


@app.route('/servers/add', methods=['POST'])
def add_server():
    servers = load_servers_config()
    new_alias = (request.form.get('alias') or "").strip()
    if not new_alias:
        flash("Server alias is required.", "error")
        return redirect('../servers')
    if any(s['alias'] == new_alias for s in servers):
        flash(f"Server alias '{new_alias}' already exists.", "error")
        return redirect('../servers')

    poll_int = _parse_poll_interval(request.form.get('poll_interval_seconds'))
    snmp_comm = request.form.get('snmp_community')
    if snmp_comm is not None:
        snmp_comm = snmp_comm.strip()
    else:
        snmp_comm = ""

    new_server = {
        "alias": new_alias,
        "idrac_ip": (request.form.get('idrac_ip') or "").strip(),
        "idrac_username": request.form.get('idrac_username') or "root",
        "idrac_password": request.form.get('idrac_password') or "",
        "enabled": True,
        "fan_control_enabled": request.form.get('fan_control_enabled') == 'true',
        "disable_pcie_cooling_response": request.form.get('disable_pcie_cooling_response') == 'true',
        "on_fan_fault": _parse_on_fan_fault(request.form.get('on_fan_fault')),
        "min_safe_fan_speed": _parse_min_safe_fan_speed(request.form.get('min_safe_fan_speed')),
        "snmp_enabled": request.form.get('snmp_enabled') in ('true', 'on', '1'),
        "snmp_community": snmp_comm,
        "snmp_port": _parse_snmp_port(request.form.get('snmp_port')),
        "disk_poll_minutes": _parse_disk_poll_minutes(request.form.get('disk_poll_minutes')),
        "fan_mode": request.form.get('fan_mode') or "simple",
        "base_fan_speed_percent": _int_field(request.form, 'base_fan_speed_percent', 20),
        "low_temp_threshold": _int_field(request.form, 'low_temp_threshold', 45),
        "high_temp_fan_speed_percent": _int_field(request.form, 'high_temp_fan_speed_percent', 50),
        "critical_temp_threshold": _int_field(request.form, 'critical_temp_threshold', 65),
        "poll_interval_seconds": poll_int,
        "pid_config": parse_and_validate_pid_config(request.form),
        "fan_curve": [],
    }
    if (request.form.get('fan_mode') or "simple") == "target":
        raw_min = request.form.get('min_speed')
        raw_max = request.form.get('max_speed')
        if raw_min not in (None, "") and raw_max not in (None, "") and _to_int(raw_min, 15) > _to_int(raw_max, 95):
            flash("PID minimum fan speed cannot exceed maximum fan speed.", "error")
            return redirect('../servers')

    if server_manager is not None:
        try:
            warn_msg = server_manager.add_server(new_server)
            if warn_msg:
                flash(warn_msg, "error")
            else:
                flash("Saved and applied.", "success")
        except ValueError as e:
            flash(str(e), "error")
        return redirect('../servers')

    servers.append(new_server)
    save_servers_config(servers)
    return redirect('../servers')


@app.route('/servers/edit/<alias>')
def edit_server_form(alias):
    servers = load_servers_config()
    server_to_edit = next((s for s in servers if s['alias'] == alias), None)
    if server_to_edit:
        server_to_edit.setdefault('fan_mode', 'simple')
        server_to_edit.setdefault('fan_curve', [])
        server_to_edit.setdefault('poll_interval_seconds', None)
        pid_cfg = server_to_edit.setdefault('pid_config', {})
        if pid_cfg.get('target_temp') is None or pid_cfg.get('target_temp') == "":
            pid_cfg['target_temp'] = 50
        if pid_cfg.get('min_speed') is None or pid_cfg.get('min_speed') == "":
            pid_cfg['min_speed'] = 15
        if pid_cfg.get('max_speed') is None or pid_cfg.get('max_speed') == "":
            pid_cfg['max_speed'] = 95
        if pid_cfg.get('deadband') is None or pid_cfg.get('deadband') == "":
            pid_cfg['deadband'] = 0.75
        if pid_cfg.get('ti_seconds') is None or pid_cfg.get('ti_seconds') == "":
            pid_cfg['ti_seconds'] = 300.0
        if pid_cfg.get('ramp_down_percent_per_min') is None or pid_cfg.get('ramp_down_percent_per_min') == "":
            pid_cfg['ramp_down_percent_per_min'] = 4
        server_to_edit.setdefault('fan_control_enabled', True)
        server_to_edit.setdefault('disable_pcie_cooling_response', False)
        server_to_edit.setdefault('on_fan_fault', 'dell_auto')
        server_to_edit.setdefault('min_safe_fan_speed', 20)
        server_to_edit.setdefault('snmp_enabled', False)
        server_to_edit.setdefault('snmp_community', '')
        server_to_edit.setdefault('snmp_port', 161)
        server_to_edit.setdefault('disk_poll_minutes', 10)
        return render_template('edit_server.html', server=server_to_edit)
    flash(f"Server '{alias}' not found.", "error")
    return redirect('../../servers')


@app.route('/servers/update/<alias>', methods=['POST'])
def update_server(alias):
    servers = load_servers_config()
    server_to_update = next((s for s in servers if s['alias'] == alias), None)
    if not server_to_update:
        flash(f"Server '{alias}' not found.", "error")
        return redirect('../../servers')

    server_to_update = dict(server_to_update)
    server_to_update['idrac_ip'] = (request.form.get('idrac_ip') or "").strip()
    server_to_update['idrac_username'] = request.form.get('idrac_username') or "root"
    new_password = request.form.get('idrac_password')
    if new_password:
        server_to_update['idrac_password'] = new_password
    server_to_update['enabled'] = request.form.get('enabled') == 'true'
    server_to_update['fan_control_enabled'] = request.form.get('fan_control_enabled') == 'true'
    server_to_update['disable_pcie_cooling_response'] = request.form.get('disable_pcie_cooling_response') == 'true'
    server_to_update['on_fan_fault'] = _parse_on_fan_fault(request.form.get('on_fan_fault'))
    server_to_update['min_safe_fan_speed'] = _parse_min_safe_fan_speed(request.form.get('min_safe_fan_speed'))
    server_to_update['snmp_enabled'] = request.form.get('snmp_enabled') in ('true', 'on', '1')
    new_community = request.form.get('snmp_community')
    if new_community is not None and new_community.strip() != "":
        server_to_update['snmp_community'] = new_community.strip()
    elif 'snmp_community' not in server_to_update:
        server_to_update['snmp_community'] = ""
    server_to_update['snmp_port'] = _parse_snmp_port(request.form.get('snmp_port'))
    server_to_update['disk_poll_minutes'] = _parse_disk_poll_minutes(request.form.get('disk_poll_minutes'))

    server_to_update['fan_mode'] = request.form.get('fan_mode') or 'simple'

    server_to_update['base_fan_speed_percent'] = _int_field(request.form, 'base_fan_speed_percent', 20)
    server_to_update['low_temp_threshold'] = _int_field(request.form, 'low_temp_threshold', 45)
    server_to_update['high_temp_fan_speed_percent'] = _int_field(request.form, 'high_temp_fan_speed_percent', 50)
    server_to_update['critical_temp_threshold'] = _int_field(request.form, 'critical_temp_threshold', 65)

    server_to_update['poll_interval_seconds'] = _parse_poll_interval(request.form.get('poll_interval_seconds'))
    server_to_update['pid_config'] = parse_and_validate_pid_config(request.form)

    fan_curve = []
    i = 0
    while True:
        temp = request.form.get(f'curve_temp_{i}')
        speed = request.form.get(f'curve_speed_{i}')
        if temp and speed:
            try:
                fan_curve.append({'temp': int(temp), 'speed': int(speed)})
            except ValueError:
                flash(f"Invalid fan curve value at point {i + 1}; it was ignored.", "error")
            i += 1
        else:
            break
    server_to_update['fan_curve'] = sorted(fan_curve, key=lambda p: p['temp'])

    if server_to_update['fan_mode'] == "target":
        raw_min = request.form.get('min_speed')
        raw_max = request.form.get('max_speed')
        if raw_min not in (None, "") and raw_max not in (None, "") and _to_int(raw_min, 15) > _to_int(raw_max, 95):
            flash("PID minimum fan speed cannot exceed maximum fan speed.", "error")
            return redirect('../../servers')

    if server_manager is not None:
        try:
            warn_msg = server_manager.apply_settings(alias, server_to_update)
            if warn_msg:
                flash(warn_msg, "error")
            else:
                flash("Saved and applied.", "success")
        except ValueError as e:
            flash(str(e), "error")
        return redirect('../../servers')

    idx = next(i for i, s in enumerate(servers) if s['alias'] == alias)
    servers[idx] = server_to_update
    save_servers_config(servers)
    return redirect('../../servers')


@app.route('/servers/delete/<alias>', methods=['POST'])
def delete_server(alias):
    if server_manager is not None:
        server_manager.remove_server(alias)
        flash("Saved and applied.", "success")
        return redirect('../../servers')

    servers = load_servers_config()
    servers_to_keep = [s for s in servers if s['alias'] != alias]
    if len(servers_to_keep) < len(servers):
        save_servers_config(servers_to_keep)
        try:
            from .main import delete_pid_state
            delete_pid_state(alias)
        except Exception:
            try:
                from app.main import delete_pid_state
                delete_pid_state(alias)
            except Exception:
                pass
    else:
        flash(f"Server '{alias}' not found.", "error")
    return redirect('../../servers')


@app.route('/servers/reset_model/<alias>', methods=['POST'])
def reset_learned_model(alias):
    if server_manager is not None:
        try:
            server_manager.reset_learned_model(alias)
            flash(f"Reset learned fan model for '{alias}'.", "success")
        except ValueError as e:
            flash(str(e), "error")
        return redirect('../../servers')

    servers = load_servers_config()
    if not any(s.get('alias') == alias for s in servers):
        flash(f"Server '{alias}' not found.", "error")
        return redirect('../../servers')

    try:
        from .main import delete_pid_state
        delete_pid_state(alias, filepath=PID_STATE_FILE)
    except Exception:
        try:
            from app.main import delete_pid_state
            delete_pid_state(alias, filepath=PID_STATE_FILE)
        except Exception:
            pass
    flash(f"Reset learned fan model for '{alias}'.", "success")
    return redirect('../../servers')


@app.route('/servers/test_snmp/<alias>', methods=['POST'])
def test_snmp(alias):
    servers = load_servers_config()
    server = next((s for s in servers if s['alias'] == alias), None)
    if not server:
        return {"success": False, "error": f"Server '{alias}' not found.", "disks": [], "raw": ""}, 404

    data = request.get_json(silent=True) or request.form
    host = (data.get('idrac_ip') or server.get('idrac_ip') or "").strip()
    community = data.get('snmp_community')
    if community is None or community.strip() == "":
        community = server.get('snmp_community', '')
    else:
        community = community.strip()
    port = _parse_snmp_port(data.get('snmp_port') if data.get('snmp_port') is not None else server.get('snmp_port', 161))

    if not community:
        return {"success": False, "error": "SNMP community string is not set.", "disks": [], "raw": ""}, 200

    def _redact(text):
        if not text or not community:
            return text
        return str(text).replace(community, "<redacted>")

    cmd = ["snmpwalk", "-v2c", "-c", community, "-On", "-t", "3", "-r", "1", f"{host}:{port}", "1.3.6.1.4.1.674.10892.5.5.1.20.130.4.1"]
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
        raw_output = _redact((res.stdout or "") + (res.stderr or ""))
        if res.returncode != 0:
            err_msg = _redact((res.stderr or res.stdout).strip()).splitlines()
            reason = err_msg[0] if err_msg else f"snmpwalk exited with {res.returncode}"
            return {"success": False, "error": reason, "disks": [], "raw": raw_output}, 200

        disks_dict = disk_health.parse_walk(res.stdout)
        if not disks_dict:
            return {"success": False, "error": "No physical disks returned (SNMP agent off, wrong community, or no RAID controller).", "disks": [], "raw": raw_output}, 200

        disks_list = []
        for disk in disks_dict.values():
            bay_match = re.search(r'Disk\.Bay\.(\d+)', disk.get('fqdn') or '')
            bay = int(bay_match.group(1)) if bay_match else disk['index'] - 1
            d_copy = dict(disk)
            d_copy['bay'] = bay
            disks_list.append(d_copy)

        return {"success": True, "error": None, "disks": disks_list, "raw": raw_output}, 200
    except FileNotFoundError:
        return {"success": False, "error": "snmpwalk is not installed in this container.", "disks": [], "raw": ""}, 200
    except subprocess.TimeoutExpired:
        return {"success": False, "error": "snmpwalk timed out.", "disks": [], "raw": ""}, 200
    except Exception as e:
        return {"success": False, "error": _redact(str(e)), "disks": [], "raw": ""}, 200


_IPV4_RE = re.compile(
    r"(?<!firmware version: )(?<!\d\.)\b(?:(?:25[0-5]|2[0-4]\d|1?\d?\d)\.){3}(?:25[0-5]|2[0-4]\d|1?\d?\d)\b(?!\.\d)"
)
_IPV6_RE = re.compile(
    r"\[(?:[0-9a-fA-F]{0,4}:){2,7}[0-9a-fA-F]{0,4}\]|\b(?:[0-9a-fA-F]{1,4}:){3,7}[0-9a-fA-F]{1,4}\b|\b(?:[0-9a-fA-F]{1,4}:)+:(?:[0-9a-fA-F]{1,4}:)*[0-9a-fA-F]{1,4}\b"
)
_SERIAL_LOG_RE = re.compile(
    r"(?i)\b(Product\s+Serial|Serial\s+Number|Service\s+Tag|serial)\s*([:=])\s*(['\"]?[A-Za-z0-9_-]+['\"]?)"
)
_CLI_SECRET_FLAG_RE = re.compile(r"((?:^|\s)(?:-P|-c|--password|--community))\s+(\S+)")
_KV_SECRET_LOG_RE = re.compile(
    r"(?i)\b(password|passwd|ipmi_password|mqtt_password|snmp_community|community|secret|token)\s*([:=])\s*(\S+)"
)


def _collect_secret_values_from_obj(obj, out_set):
    if isinstance(obj, dict):
        for k, v in obj.items():
            k_lower = str(k).lower()
            if any(sub in k_lower for sub in ("pass", "community", "secret", "token", "serial", "service_tag", "idrac_ip")):
                if isinstance(v, str) and v.strip():
                    out_set.add(v.strip())
            _collect_secret_values_from_obj(v, out_set)
    elif isinstance(obj, list):
        for item in obj:
            _collect_secret_values_from_obj(item, out_set)


def _collect_diagnostics_redaction_tokens(servers):
    tokens = set()
    _collect_secret_values_from_obj(servers, tokens)
    _collect_secret_values_from_obj(global_config, tokens)

    if server_manager is not None:
        _collect_secret_values_from_obj(getattr(server_manager, "global_opts", {}), tokens)
        for w in getattr(server_manager, "workers", []):
            _collect_secret_values_from_obj(getattr(w, "config", {}), tokens)
            ipmi_obj = getattr(w, "ipmi", None)
            if ipmi_obj is not None:
                for attr in ("password", "ip"):
                    val = getattr(ipmi_obj, attr, None)
                    if isinstance(val, str) and val.strip():
                        tokens.add(val.strip())
            mqtt_obj = getattr(w, "mqtt", None)
            if mqtt_obj is not None:
                val = getattr(mqtt_obj, "password", None)
                if isinstance(val, str) and val.strip():
                    tokens.add(val.strip())
            s_info = getattr(w, "server_info", None)
            if isinstance(s_info, dict):
                serial_val = s_info.get("serial")
                if isinstance(serial_val, str) and serial_val.strip():
                    tokens.add(serial_val.strip())
            poller = getattr(w, "disk_poller", None)
            if poller is not None:
                for attr in ("community", "host"):
                    val = getattr(poller, attr, None)
                    if isinstance(val, str) and val.strip():
                        tokens.add(val.strip())
                last_disks = getattr(poller, "last_disks", None)
                if isinstance(last_disks, dict):
                    for d in last_disks.values():
                        if isinstance(d, dict):
                            d_ser = d.get("serial")
                            if isinstance(d_ser, str) and d_ser.strip():
                                tokens.add(d_ser.strip())

    return sorted(tokens, key=len, reverse=True)


def _redact_diagnostics_text(text, sorted_tokens, redact_ips=True):
    if text is None:
        return None
    out = str(text)
    for tok in sorted_tokens:
        out = out.replace(tok, "<redacted>")
    out = _CLI_SECRET_FLAG_RE.sub(r"\1 <redacted>", out)
    out = _KV_SECRET_LOG_RE.sub(r"\1\2<redacted>", out)
    out = _SERIAL_LOG_RE.sub(r"\1\2 <redacted>", out)
    if redact_ips:
        out = _IPV6_RE.sub("<redacted-ip>", out)
        out = _IPV4_RE.sub("<redacted-ip>", out)
    return out


def _get_live_statuses_by_alias():
    by_alias = {}
    for item in load_all_servers_status():
        if isinstance(item, dict) and item.get("alias"):
            by_alias[item["alias"]] = item

    main_mod = sys.modules.get("app.main")
    if main_mod is None:
        try:
            from . import main as main_mod
        except Exception:
            main_mod = None
    if main_mod is not None:
        lock = getattr(main_mod, "status_lock", None)
        all_st = getattr(main_mod, "ALL_SERVERS_STATUS", None)
        if isinstance(all_st, dict):
            if lock is not None:
                with lock:
                    snap = copy.deepcopy(all_st)
            else:
                snap = copy.deepcopy(all_st)
            for alias, st in snap.items():
                if isinstance(st, dict):
                    by_alias[alias] = st
    return by_alias


@app.route('/diagnostics', methods=['GET'])
def download_diagnostics():
    servers = load_servers_config()
    addon_name, addon_version = _get_addon_meta()
    redaction_tokens = _collect_diagnostics_redaction_tokens(servers)
    statuses = _get_live_statuses_by_alias()

    servers_diag = []
    for srv in servers:
        if not isinstance(srv, dict):
            continue
        raw_alias = srv.get("alias") or ""
        worker = server_manager.get_worker(raw_alias) if server_manager is not None else None
        st = statuses.get(raw_alias, {})

        w_info = getattr(worker, "server_info", {}) if worker is not None else {}
        raw_model = w_info.get("model") or st.get("model")
        raw_firmware = w_info.get("firmware") or st.get("firmware")
        raw_last_poll = (
            getattr(worker, "_last_successful_poll_iso", None)
            if worker is not None and getattr(worker, "_last_successful_poll_iso", None)
            else st.get("last_successful_poll")
        )

        cpus_count = len(st.get("cpu_temps_c") or [])
        fans_list = st.get("actual_fan_rpms")
        if fans_list is not None:
            fans_count = len(fans_list)
        elif worker is not None:
            fans_count = len(getattr(worker, "_fan_readings", {}) or {})
        else:
            fans_count = 0

        psus_count = len(st.get("psu_statuses") or {})

        disks_list = st.get("disks")
        if disks_list is not None and len(disks_list) > 0:
            disks_count = len(disks_list)
        elif worker is not None and getattr(worker, "disk_poller", None) is not None:
            disks_count = len(getattr(worker.disk_poller, "last_disks", {}) or {})
        elif disks_list is not None:
            disks_count = len(disks_list)
        else:
            disks_count = len(getattr(worker, "current_disks", []) or []) if worker is not None else 0

        servers_diag.append({
            "alias": _redact_diagnostics_text(raw_alias, redaction_tokens, redact_ips=True),
            "model": _redact_diagnostics_text(raw_model, redaction_tokens, redact_ips=True),
            "idrac_firmware": _redact_diagnostics_text(raw_firmware, redaction_tokens, redact_ips=False),
            "fan_mode": srv.get("fan_mode") or "simple",
            "snmp_enabled": bool(srv.get("snmp_enabled", False)),
            "sensor_counts": {
                "cpus": cpus_count,
                "fans": fans_count,
                "psus": psus_count,
                "disks": disks_count,
            },
            "last_successful_poll": raw_last_poll,
        })

    raw_logs = log_buffer.get_recent_logs(limit=50) if log_buffer is not None else []
    redacted_logs = [
        _redact_diagnostics_text(line, redaction_tokens, redact_ips=True)
        for line in raw_logs
    ]

    payload = {
        "addon": {
            "name": addon_name,
            "version": addon_version,
        },
        "servers": servers_diag,
        "logs": redacted_logs,
    }
    return Response(
        json.dumps(payload, indent=2),
        mimetype="application/json",
        headers={"Content-Disposition": "attachment; filename=ha-idrac-diagnostics.json"},
    )


@app.route('/servers/export', methods=['GET'])
def export_servers():
    include_learned = str(request.args.get('include_learned', '')).lower() in ('1', 'true', 'on', 'yes')
    servers = load_servers_config()
    pid_states = _load_pid_states_for_export() if include_learned else {}
    addon_name, addon_version = _get_addon_meta()

    exported = []
    for srv in servers:
        clean = _strip_secrets(copy.deepcopy(srv))
        clean.pop("pid_state", None)
        alias = clean.get("alias")
        if include_learned and alias in pid_states and pid_states[alias] is not None:
            clean["pid_state"] = _strip_secrets(copy.deepcopy(pid_states[alias]))
        exported.append(clean)

    payload = {
        "format": "ha-idrac-servers",
        "version": 1,
        "addon": {
            "name": addon_name,
            "version": addon_version,
        },
        "servers": exported,
    }
    return Response(
        json.dumps(payload, indent=2),
        mimetype="application/json",
        headers={"Content-Disposition": "attachment; filename=ha-idrac-servers.json"},
    )


@app.route('/servers/import', methods=['POST'])
def import_servers():
    uploaded = request.files.get('file')
    if not uploaded or not uploaded.filename:
        flash("Import rejected: please select a .json file to upload.", "error")
        return redirect('../servers')
    if not uploaded.filename.lower().endswith('.json'):
        flash("Import rejected: only .json files are accepted.", "error")
        return redirect('../servers')

    raw_bytes = uploaded.read(_MAX_IMPORT_BYTES + 1)
    if len(raw_bytes) > _MAX_IMPORT_BYTES:
        flash("Import rejected: file exceeds the 1 MB maximum size.", "error")
        return redirect('../servers')

    try:
        data = json.loads(raw_bytes.decode('utf-8'))
    except (UnicodeDecodeError, json.JSONDecodeError):
        flash("Import rejected: file is not valid JSON.", "error")
        return redirect('../servers')

    if (not isinstance(data, dict)
            or data.get("format") != "ha-idrac-servers"
            or data.get("version") != 1
            or not isinstance(data.get("servers"), list)):
        flash("Import rejected: missing or unsupported 'ha-idrac-servers' version 1 format marker.", "error")
        return redirect('../servers')

    prepared = []
    problems = []
    for idx, entry in enumerate(data["servers"]):
        if not isinstance(entry, dict):
            problems.append(f"Server #{idx + 1}: entry must be a JSON object.")
            continue
        srv = copy.deepcopy(entry)
        pid_state = srv.pop("pid_state", None)
        srv["enabled"] = False
        srv["idrac_password"] = ""
        srv["snmp_community"] = ""
        for k in list(srv.keys()):
            if any(sub in str(k).lower() for sub in _SECRET_KEY_SUBSTRINGS):
                srv[k] = ""
        try:
            _validate_server_dict(srv)
            prepared.append((srv, pid_state))
        except (ValueError, TypeError) as exc:
            label = (srv.get("alias") or "").strip() or f"Server #{idx + 1}"
            problems.append(f"{label}: {exc}")

    if problems:
        flash("Import rejected (no servers were imported): " + "; ".join(problems), "error")
        return redirect('../servers')

    existing = load_servers_config()
    existing_aliases = {s.get("alias") for s in existing}
    imported_aliases = []
    skipped_aliases = []

    for srv, pid_state in prepared:
        alias = srv["alias"]
        if alias in existing_aliases:
            skipped_aliases.append(alias)
            continue
        existing_aliases.add(alias)
        valid_pid = _validate_and_save_imported_pid_state(alias, pid_state)
        if server_manager is not None:
            server_manager.add_server(srv, pid_state=valid_pid)
        else:
            existing.append(srv)
        imported_aliases.append(alias)

    if server_manager is None and imported_aliases:
        with config_lock:
            parent = os.path.dirname(SERVERS_CONFIG_FILE) or "."
            os.makedirs(parent, exist_ok=True)
            fd, tmp_path = tempfile.mkstemp(dir=parent, prefix=".servers_config_", suffix=".tmp")
            with os.fdopen(fd, "w") as f:
                json.dump(existing, f, indent=4)
            os.replace(tmp_path, SERVERS_CONFIG_FILE)

    msg_parts = []
    if imported_aliases:
        msg_parts.append(
            f"Imported {len(imported_aliases)} server(s) ({', '.join(imported_aliases)}) as disabled with blank passwords. "
            "Open each server to enter its iDRAC password (and SNMP community string if used) and enable it."
        )
    if skipped_aliases:
        msg_parts.append(f"Skipped existing alias(es): {', '.join(skipped_aliases)}.")
    if not msg_parts:
        msg_parts.append("No servers found in the uploaded file.")
    flash(" ".join(msg_parts), "success")
    return redirect('../servers')
