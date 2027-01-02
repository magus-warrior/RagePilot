"""Own one libnm client and GLib context per calling thread."""

import threading

import gi

gi.require_version('NM', '1.0')
from gi.repository import NM, GLib

_state = threading.local()


def client():
    if not hasattr(_state, 'client'):
        _state.context = GLib.MainContext.new()
        _state.context.push_thread_default()
        try:
            _state.client = NM.Client.new(None)
        finally:
            _state.context.pop_thread_default()
    context = _state.context
    # libnm queues D-Bus updates on the thread's GLib main context. Neither
    # the asyncio loop nor HTTPServer dispatches GLib sources automatically.
    for _ in range(256):
        if not context.pending():
            break
        context.iteration(False)
    if not _state.client.get_nm_running():
        raise RuntimeError('NetworkManager unavailable')
    return _state.client
