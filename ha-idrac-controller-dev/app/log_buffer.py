# HA-iDRAC/ha-idrac-controller-dev/app/log_buffer.py
"""Thread-safe in-memory ring buffer of recent log lines for diagnostics."""
from collections import deque
import logging
import threading

_MAX_LINES = 200
_lock = threading.Lock()
_buffer = deque(maxlen=_MAX_LINES)
_handler_installed = False


def record_log(message):
    if message is None:
        return
    lines = str(message).splitlines()
    with _lock:
        for line in lines:
            stripped = line.rstrip("\r\n")
            if stripped:
                _buffer.append(stripped)


def get_recent_logs(limit=50):
    if limit <= 0:
        return []
    with _lock:
        items = list(_buffer)
    return items[-limit:]


def clear_logs():
    with _lock:
        _buffer.clear()


class _BufferLogHandler(logging.Handler):
    def emit(self, record):
        try:
            record_log(self.format(record))
        except Exception:
            pass


def install_logging_handler():
    global _handler_installed
    with _lock:
        if _handler_installed:
            return
        _handler_installed = True
    handler = _BufferLogHandler()
    handler.setFormatter(logging.Formatter("[%(levelname)s] %(message)s"))
    logging.getLogger().addHandler(handler)
