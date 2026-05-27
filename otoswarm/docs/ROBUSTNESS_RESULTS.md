# OtoSwarm — Robustness Results

Stress tests: drone dropout, Byzantine spoofing, comm packet loss.

## A. Dropout — drone disabled at t=10s

How fast does formation recover (within 1.5× pre-drop error)?

| Formation | Mean recovery (s) | Pre-drop err (m) | Post-drop err (m) |
|---|---|---|---|
| v | 2.3 | 0.77 | 0.85 |
| encircle | 1.8 | 0.77 | 0.77 |
| line | 8.2 | 0.77 | 2.86 |

**Best dropout-resilient:** `encircle`

## B. Byzantine spoof detection

Spoofed drone reports offset N meters. How fast does streaming filter reject?

| Spoof offset (m) | Detect rate | Mean detect time (ms) |
|---|---|---|
| 2.0 | 100% | 0 |
| 5.0 | 100% | 0 |
| 10.0 | 100% | 0 |
| 20.0 | 100% | 0 |

## C. Comm packet loss

Random packet drop %. Mean slot err over 30s sim.

| Formation | Loss 0% | 10% | 30% | 50% | 70% |
|---|---|---|---|---|---|
| v | 0.77m | 0.77m | 0.77m | 0.77m | 0.77m |
| encircle | 0.77m | 0.77m | 0.77m | 0.77m | 0.77m |
| line | 1.10m | 1.10m | 1.10m | 1.10m | 1.10m |

_Generated: 2026-05-22 04:19:38_
