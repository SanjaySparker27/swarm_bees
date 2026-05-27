#!/usr/bin/env python3
"""MAVLink relay — multiplex N PX4 GCS streams into single QGC link.

PX4 SITL multi-instance sends GCS MAVLink stream from each instance to a
remote port (configurable). We listen on N upstream ports and forward all
packets to a single downstream port that QGC connects to.

Default:
  Listen:  0.0.0.0 port 18570..18574  (PX4 sends here as 'local')
  Forward: 127.0.0.1 port 14550       (QGC listens here)

Each PX4 instance has unique sysid (1..5), so QGC sees 5 vehicles natively.
"""
from __future__ import annotations
import argparse
import socket
import select
import threading


def relay(upstream_ports: list[int], downstream_port: int) -> None:
    socks = []
    for p in upstream_ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("0.0.0.0", p))
        except OSError as e:
            print(f"[relay] cannot bind {p}: {e}; skipping")
            continue
        socks.append((p, s))
    if not socks:
        raise SystemExit("[relay] no upstream sockets bound")

    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    qgc_addr = ("127.0.0.1", downstream_port)

    print(f"[relay] listening upstream: {[p for p,_ in socks]}")
    print(f"[relay] forwarding to QGC:  {qgc_addr}")
    print("[relay] Open QGC and add UDP comm link 'Listening port 14550'")

    while True:
        ready, _, _ = select.select([s for _, s in socks], [], [])
        for s in ready:
            try:
                data, src = s.recvfrom(65536)
                out.sendto(data, qgc_addr)
            except Exception:
                continue


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--up-base", type=int, default=18570)
    ap.add_argument("--down", type=int, default=14550)
    args = ap.parse_args()
    relay([args.up_base + i for i in range(args.n)], args.down)


if __name__ == "__main__":
    main()
