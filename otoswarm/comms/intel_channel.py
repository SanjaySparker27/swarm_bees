"""One-way intel channel.

Team B publishes its location into the intel multicast group.
Team A subscribes read-only — no replies, no writes from Team A side.

In real world, this models:
  - Visual peer detection (Team A's cameras spot Team B's AprilTag)
  - Passive RF beacon / IFF transponder
  - Ground radar feed pushed to Team A only

In SITL, we cheat by exposing a separate multicast group with one-direction
publish/subscribe semantics enforced by the agent code (not the network).
"""
from __future__ import annotations
import json
import socket
import struct
import threading
from typing import Callable


class IntelPublisher:
    """Team B side — only publishes."""
    def __init__(self, group: str, port: int, drone_id: int):
        self.group = group
        self.port = port
        self.drone_id = drone_id
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)

    def publish_location(self, pose: list[float], vel: list[float] | None = None) -> None:
        msg = {
            "src": self.drone_id,
            "team": "B",
            "pose": pose,
            "vel": vel or [0, 0, 0],
        }
        self._sock.sendto(json.dumps(msg).encode("utf-8"), (self.group, self.port))

    def close(self) -> None:
        self._sock.close()


class IntelSubscriber:
    """Team A side — only listens, never writes."""
    def __init__(self, group: str, port: int):
        self.group = group
        self.port = port
        self._handlers: list[Callable[[dict], None]] = []
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self._sock.bind(("", port))
        mreq = struct.pack("4sl", socket.inet_aton(group), socket.INADDR_ANY)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        self._run = True
        self._t = threading.Thread(target=self._rx_loop, daemon=True)
        self._t.start()
        self.latest: dict | None = None

    def on_intel(self, cb: Callable[[dict], None]) -> None:
        self._handlers.append(cb)

    def _rx_loop(self) -> None:
        while self._run:
            try:
                data, _ = self._sock.recvfrom(65536)
                msg = json.loads(data.decode("utf-8"))
                self.latest = msg
                for cb in self._handlers:
                    cb(msg)
            except Exception:
                continue

    def close(self) -> None:
        self._run = False
        self._sock.close()
