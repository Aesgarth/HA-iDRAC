import json
import os
import subprocess
import sys
import tempfile
import time

HEARTBEAT_FILE = os.environ.get("IDRAC_HEARTBEAT_FILE", "/tmp/idrac_heartbeat.json")
SERVERS_CONFIG_FILE = os.environ.get("IDRAC_SERVERS_CONFIG_FILE", "/data/servers_config.json")
STALE_SECONDS = 180
CHECK_SECONDS = 30
AUTO_ARGS = ["raw", "0x30", "0x30", "0x01", "0x01"]


def write_heartbeat(servers, path=HEARTBEAT_FILE, now=None):
    """servers: list of dicts {id, host, user} currently under manual fan control."""
    data = {"time": now if now is not None else time.time(), "servers": servers}
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path) or ".")
    with os.fdopen(fd, "w") as f:
        json.dump(data, f)
    os.chmod(tmp, 0o600)
    os.replace(tmp, path)


def stale_servers(path=HEARTBEAT_FILE, now=None, stale_seconds=STALE_SECONDS):
    now = now if now is not None else time.time()
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return []
    if now - data.get("time", 0) < stale_seconds:
        return []
    return data.get("servers", [])


def _resolve_password(server, config_path=None):
    if "password" in server and server["password"] is not None:
        return server["password"]
    cfg_file = config_path or SERVERS_CONFIG_FILE
    try:
        with open(cfg_file, "r", encoding="utf-8") as f:
            entries = json.load(f)
    except (OSError, ValueError):
        return ""
    if not isinstance(entries, list):
        return ""
    srv_id = server.get("id")
    srv_host = server.get("host")
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        if srv_id and entry.get("alias") == srv_id:
            return entry.get("idrac_password") or ""
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        if srv_host and entry.get("idrac_ip") == srv_host:
            return entry.get("idrac_password") or ""
    return ""


def hand_back(server, runner=subprocess.run, config_path=None):
    cmd = ["ipmitool", "-I", "lanplus", "-H", server["host"], "-U", server["user"], "-E"] + AUTO_ARGS
    env = dict(os.environ, IPMI_PASSWORD=_resolve_password(server, config_path=config_path))
    return runner(cmd, env=env, capture_output=True, timeout=20).returncode == 0


def clear(path=HEARTBEAT_FILE):
    write_heartbeat([], path)


def run_forever(path=HEARTBEAT_FILE, sleep=time.sleep, runner=subprocess.run, once=False):
    while True:
        stale = stale_servers(path)
        if stale:
            done = [s for s in stale if hand_back(s, runner)]
            for s in done:
                print(f"watchdog: handed {s['host']} back to Dell auto", flush=True)
            if len(done) == len(stale):
                clear(path)
        if once:
            return
        sleep(CHECK_SECONDS)


if __name__ == "__main__":
    run_forever()
    sys.exit(0)

