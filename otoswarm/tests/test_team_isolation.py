"""Team config parsing + member lookup."""
import yaml
from pathlib import Path
from otoswarm.core.team import parse_teams, team_of


def _cfg():
    return yaml.safe_load((Path(__file__).resolve().parents[1] / "configs/swarm.yaml").read_text())


def test_two_teams_parsed():
    teams, intel = parse_teams(_cfg())
    assert "A" in teams and "B" in teams
    assert len(teams["A"].members) == 4
    assert teams["B"].members == [4]


def test_team_isolation_groups_unique():
    teams, _ = parse_teams(_cfg())
    assert teams["A"].multicast_group != teams["B"].multicast_group


def test_intel_one_way():
    _, intel = parse_teams(_cfg())
    assert intel.publisher_team == "B"
    assert "A" in intel.subscriber_teams
    assert "B" not in intel.subscriber_teams


def test_team_of_lookup():
    cfg = _cfg()
    teams, _ = parse_teams(cfg)
    for i in range(4):
        assert team_of(i, teams) == "A"
    assert team_of(4, teams) == "B"
