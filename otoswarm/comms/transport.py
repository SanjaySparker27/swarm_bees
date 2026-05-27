"""Abstract pub/sub transport. Backends: ros2_dds, mavlink_mesh, udp_multicast."""
from __future__ import annotations
import json
import socket
import struct
import threading
from typing import Callable


class UDPMulticastTransport:
    """Simple UDP multicast for SITL — replace with ROS2 DDS or MAVLink mesh in real deploy."""
    def __init__(self, group: str = "239.10.10.10", port: int = 5555):
        self.group = group
        self.port = port
        self._handlers: dict[str, list[Callable]] = {}
        self._sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock_tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
        self._sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._sock_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # SO_REUSEPORT lets >1 process bind same port on macOS/BSD
        if hasattr(socket, "SO_REUSEPORT"):
            self._sock_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self._sock_rx.bind(("", port))
        mreq = struct.pack("4sl", socket.inet_aton(group), socket.INADDR_ANY)
        self._sock_rx.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        self._run = True
        self._t = threading.Thread(target=self._rx_loop, daemon=True)
        self._t.start()

    def publish(self, topic: str, payload: dict) -> None:
        msg = json.dumps({"topic": topic, "payload": payload}).encode("utf-8")
        self._sock_tx.sendto(msg, (self.group, self.port))

    def subscribe(self, topic: str, cb: Callable[[dict], None]) -> None:
        self._handlers.setdefault(topic, []).append(cb)

    def _rx_loop(self) -> None:
        while self._run:
            try:
                data, _ = self._sock_rx.recvfrom(65536)
                msg = json.loads(data.decode("utf-8"))
                for cb in self._handlers.get(msg["topic"], []):
                    cb(msg["payload"])
            except Exception:
                continue

    def close(self) -> None:
        self._run = False
        self._sock_tx.close()
        self._sock_rx.close()
