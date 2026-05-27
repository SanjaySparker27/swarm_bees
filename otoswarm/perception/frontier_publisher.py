"""Synthetic frontier task publisher.

Generates frontier exploration tasks at random points in the arena. Used
to drive CBBA assignment visualization — Team A drones bid + claim tasks
mid-chase. Publishes to multicast channel that the webui subscribes to.

Each task: {id, pos, reward, claimed_by, ts}.
"""
from __future__ import annotations
import json
import random
import socket
import threading
import time


GROUP = "239.10.10.40"
PORT = 5560
ARENA = 12.0


class FrontierPublisher:
    def __init__(self, n_tasks: int = 8, period_s: float = 5.0,
                 group: str = GROUP, port: int = PORT):
        self.n_tasks = n_tasks
        self.period_s = period_s
        self.group = group
        self.port = port
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
        self.tasks: dict[str, dict] = {}
        self._run = False
        self._t: threading.Thread | None = None

    def _generate(self) -> None:
        for i in range(self.n_tasks):
            tid = f"frontier_{int(time.time())}_{i}"
            self.tasks[tid] = {
                "id": tid,
                "pos": [random.uniform(-ARENA, ARENA),
                        random.uniform(-ARENA, ARENA),
                        5.0],
                "reward": random.uniform(1.0, 5.0),
                "claimed_by": None,
                "ts": time.time(),
            }

    def _loop(self) -> None:
        while self._run:
            # Replenish + publish
            if not self.tasks or random.random() < 0.3:
                self._generate()
            msg = json.dumps({"tasks": list(self.tasks.values())}).encode("utf-8")
            try:
                self._sock.sendto(msg, (self.group, self.port))
            except Exception:
                pass
            time.sleep(self.period_s)

    def start(self) -> None:
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def stop(self) -> None:
        self._run = False


if __name__ == "__main__":
    p = FrontierPublisher()
    p.start()
    print(f"publishing frontiers to {GROUP}:{PORT}")
    try:
        while True:
            time.sleep(5)
            print(f"  active tasks: {len(p.tasks)}")
    except KeyboardInterrupt:
        p.stop()
