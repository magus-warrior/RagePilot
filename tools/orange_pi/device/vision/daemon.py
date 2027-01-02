"""Staged Apex Vision receiver. No interface changes, control path or video files."""

import argparse
import asyncio
import contextlib
import json
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

from .return_link import Results, result_tls
from .spec import BACKENDS
from .supervisor import Supervisor
from .transport import Receiver, mutual_tls

HOST, PEER, PORT = '10.77.5.2', '10.77.5.1', 48751
LOOPBACK = '127.0.0.1'


def network(*args):
    return json.loads(
        subprocess.check_output(['/usr/bin/ip', '-j', '-4', *args], stderr=subprocess.DEVNULL, timeout=1)
    )


def usb_device():
    """Return only the routed, live point-to-point USB network, including ifindex."""
    try:
        (route,) = network('route', 'get', PEER)
        dev = route['dev']
        if route['dst'] != PEER or route.get('prefsrc') != HOST or 'gateway' in route:
            return None
        link = Path('/sys/class/net') / dev
        if (link / 'device/driver').resolve() != Path('/sys/bus/usb/drivers/cdc_ncm'):
            return None
        if (link / 'carrier').read_text().strip() != '1':
            return None
        (entry,) = network('addr', 'show', 'dev', dev)
        if any(a.get('local') == HOST and a['prefixlen'] == 30 for a in entry['addr_info']):
            return dev, entry['ifindex']
    except (OSError, ValueError, KeyError, subprocess.SubprocessError):
        pass
    return None


class Endpoint:
    def __init__(self, stream, folder):
        self.stream = stream
        self.tls, peer = mutual_tls(folder, True)
        self.receiver = Receiver(stream, peer)
        self.folder = folder
        self.connections = set()
        self.servers = []
        self.link = None

    def handle(self, callback, allowed):
        async def run(reader, writer):
            if writer.get_extra_info('peername')[0] != allowed:
                writer.close()
                return
            task = asyncio.current_task()
            self.connections.add(task)
            try:
                await callback(reader, writer)
            finally:
                self.connections.discard(task)
                writer.close()

        return run

    async def listen(self, callback, ctx, device=None):
        with contextlib.ExitStack() as guards:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            guards.callback(sock.close)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if device:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, device[0].encode() + b'\0')
                sock.bind((HOST, PORT))
                if await asyncio.to_thread(usb_device) != device:
                    raise OSError('Link changed')
            else:
                sock.bind((LOOPBACK, 0))
            sock.setblocking(False)
            server = await asyncio.start_server(
                self.handle(callback, PEER if device else LOOPBACK),
                sock=sock,
                ssl=ctx,
                backlog=4,
                limit=65536,
                ssl_handshake_timeout=3,
                ssl_shutdown_timeout=0.5,
            )
            guards.pop_all()
        self.servers.append(server)
        return sock.getsockname()[1]

    async def laboratory(self):
        video = await self.listen(self.receiver.receive, self.tls)
        tls, peer = result_tls(self.folder, True)
        results = await self.listen(Results(self.receiver, peer).serve, tls)
        return dict(mode='loopback', video=video, results=results)

    async def refresh(self):
        device = await asyncio.to_thread(usb_device)
        if device == self.link:
            return
        await self.close()
        if device:
            try:
                await self.listen(self.receiver.receive, self.tls, device)
                self.link = device
            except OSError:
                # No wildcard fallback. A busy address belongs to the existing owner.
                return

    async def close(self):
        for server in self.servers:
            server.close()
        tasks = list(self.connections)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        for server in self.servers:
            await server.wait_closed()
        self.servers.clear()
        self.link = None

    def health(self):
        stream = self.stream
        rx = self.receiver
        age = (time.monotonic_ns() - stream.last_result_ns) // 1000000 if stream.last_result_ns else None
        return dict(
            listening=bool(self.servers),
            paired=rx.session is not None,
            worker=stream.state,
            backend=stream.backend,
            result_age_ms=age,
            packets=rx.packets,
            pings=rx.pings,
            rejected=rx.rejected,
            queue=len(stream.queue),
            pending_bytes=stream.bytes,
            stats=dict(stream.stats),
            worker_stats=stream.worker_stats,
        )


async def serve(folder, lab, warm=False, backend='cpu'):
    if (
        folder.is_symlink()
        or (folder / 'local.key').is_symlink()
        or (folder / 'local.key').stat().st_mode & 0o077
    ):
        raise PermissionError('Private device identity required')
    stream = Supervisor(prewarm=warm, backend=backend)
    endpoint = Endpoint(stream, folder)
    terminate = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, terminate.set)
    health_request = asyncio.Event()
    if lab:
        loop.add_signal_handler(signal.SIGUSR1, health_request.set)
    worker = asyncio.create_task(stream.run())
    worker.add_done_callback(lambda task: terminate.set())
    try:
        if lab:
            print(json.dumps(await endpoint.laboratory()), flush=True)
        last = None
        next_report = 0
        while not terminate.is_set():
            if not lab:
                await endpoint.refresh()
            now = time.monotonic()
            state = (bool(endpoint.servers), stream.state)
            if now >= next_report or (state != last and now >= next_report - 29) or health_request.is_set():
                health_request.clear()
                report = endpoint.health()
                if lab:
                    report['worker_sample_ns'] = stream.worker_seen_ns
                print(json.dumps(report, separators=(',', ':')), flush=True)
                next_report = now + 30
                last = state
            with contextlib.suppress(TimeoutError):
                await asyncio.wait_for(terminate.wait(), 0.25 if lab else 1)
    finally:
        await endpoint.close()
        stream.close()
        await asyncio.wait_for(worker, 10)


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--lab', action='store_true', help='Loopback only with ephemeral ports')
    mode.add_argument('--usb', action='store_true', help='Staged v1 ingress only on verified NCM')
    parser.add_argument('--keys', type=Path, required=True)
    parser.add_argument('--warm', action='store_true', help='Load worker before first keyframe')
    parser.add_argument('--backend', choices=BACKENDS, default='cpu')
    args = parser.parse_args()
    if os.geteuid() == 0:
        parser.error('Use an unprivileged service identity')
    asyncio.run(serve(args.keys, args.lab, args.warm, args.backend))


if __name__ == '__main__':
    main()
