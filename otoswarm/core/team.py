"""Team manager — partitions swarm into isolated comms groups.

Team A: chaser squad (multiple drones, mesh comm via Raft+CBBA)
Team B: target (own group, no cross-team chatter)
Intel:  one-way pub/sub. Team B publishes location. Team A subscribes.
        Models real-world passive surveillance or RF beacon.

No cross-team write traffic. Enforced at transport layer.
"""
from __future__ import annotations
from dataclasses import dataclass


@dataclass
class TeamSpec:
    name: str
    members: list[int]
    multicast_group: str
    multicast_port: int
    role: str
    target_team: str | None


@dataclass
class IntelSpec:
    multicast_group: str
    multicast_port: int
    publisher_team: str
    subscriber_teams: list[str]


def team_of(drone_id: int, teams: dict[str, TeamSpec]) -> str:
    for name, spec in teams.items():
        if drone_id in spec.members:
            return name
    raise ValueError(f"drone {drone_id} not in any team")


def parse_teams(cfg: dict) -> tuple[dict[str, TeamSpec], IntelSpec]:
    teams = {}
    for name, t in cfg["teams"].items():
        if name == "intel":
            continue
        teams[name] = TeamSpec(
            name=name,
            members=t["members"],
            multicast_group=t["multicast_group"],
            multicast_port=t["multicast_port"],
            role=t["role"],
            target_team=t.get("target_team"),
        )
    intel = IntelSpec(
        multicast_group=cfg["teams"]["intel"]["multicast_group"],
        multicast_port=cfg["teams"]["intel"]["multicast_port"],
        publisher_team=cfg["teams"]["intel"]["publisher_team"],
        subscriber_teams=cfg["teams"]["intel"]["subscriber_teams"],
    )
    return teams, intel
