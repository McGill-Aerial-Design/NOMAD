# SPDX-License-Identifier: Apache-2.0
"""Owned test-only UDP/RTP to length-framed TCP bridge; never parses aircraft telemetry."""

import collections
import select
import socket
import struct
import threading

# Holds the largest measured 1080p keyframe (~650 KB) while the viewer catches up; bounds stale video.
QUEUE_BYTES = 1 << 20


class RtpRelay:
    def __init__(self, udp_port=15601, tcp_port=15761, tcp_host="127.0.0.1"):
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.client = None
        self.pending = collections.deque()
        self.queued = 0
        self.offset = 0
        self.stopping = threading.Event()
        self.stats = {
            "received": 0,
            "forwarded": 0,
            "dropped_before_client": 0,
            "dropped_backpressure": 0,
            "dropped_malformed": 0,
            "rejected_viewers": 0,
            "error": None,
        }
        try:
            # Multi-Mbit/s keyframes arrive as bursts of hundreds of datagrams; the 208 KB default overflowed.
            # The kernel caps this at twice net.core.rmem_max; the effective size is recorded, not assumed.
            self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
            self.stats["udp_receive_buffer"] = self.udp.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
            self.udp.bind(("127.0.0.1", udp_port))
            self.udp.setblocking(False)
            self.server.bind((tcp_host, tcp_port))
            self.server.listen(1)
        except BaseException:
            self.udp.close()
            self.server.close()
            raise
        self.thread = threading.Thread(target=self.run, name="NOMAD RTP relay", daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stopping.is_set():
                current = self.client
                sockets = [self.udp, self.server] + ([current] if current is not None else [])
                writable = [current] if current is not None and self.pending else []
                ready, writable, _ = select.select(sockets, writable, [], 0.1)
                if current is not None and current in ready:
                    try:
                        data = current.recv(1)
                    except BlockingIOError:
                        data = None
                    except ConnectionError:
                        data = b""
                    if data:  # Not a video viewer: those only read.
                        self.stats["rejected_viewers"] += 1
                    if data is not None:
                        self.close_client()
                if self.server in ready:
                    self.accept()
                if current in writable and current is self.client:
                    self.flush()
                if self.udp in ready:
                    self.receive()
                    self.flush()
        except OSError as error:
            if not self.stopping.is_set():
                self.stats["error"] = str(error)
        finally:
            self.close_client()

    def accept(self):
        client, _ = self.server.accept()
        if self.client is not None:
            # The relay has one queue. The first viewer keeps its video.
            self.stats["rejected_viewers"] += 1
            client.close()
            return
        self.client = client
        client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        client.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
        client.setblocking(False)

    def receive(self):
        # Empty the socket in one wake: a keyframe burst overflows the kernel buffer if each packet waits for select.
        for _ in range(1024):
            try:
                data, _ = self.udp.recvfrom(65535)
            except BlockingIOError:
                return
            if len(data) < 12 or data[0] >> 6 != 2 or data[1] & 127 != 96:
                self.stats["dropped_malformed"] += 1
                continue
            self.stats["received"] += 1
            if self.client is None:
                self.stats["dropped_before_client"] += 1
            elif self.queued + len(data) + 2 > QUEUE_BYTES:
                # Drop whole packets only, so the TCP framing stays intact for a slow viewer.
                self.stats["dropped_backpressure"] += 1
            else:
                self.pending.append(struct.pack("!H", len(data)) + data)
                self.queued += len(data) + 2

    def flush(self):
        while self.client is not None and self.pending:
            head = self.pending[0]
            try:
                sent = self.client.send(memoryview(head)[self.offset :])
            except BlockingIOError:
                return
            except ConnectionError:
                self.close_client()
                return
            if sent == 0:
                self.close_client()
                return
            self.offset += sent
            if self.offset == len(head):
                self.pending.popleft()
                self.queued -= len(head)
                self.offset = 0
                self.stats["forwarded"] += 1

    def close_client(self):
        client, self.client = self.client, None
        self.pending.clear()
        self.queued = 0
        self.offset = 0
        if client is not None:
            client.close()

    def close(self):
        self.stopping.set()
        self.close_client()
        self.udp.close()
        self.server.close()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise TimeoutError("RTP relay thread did not stop")
