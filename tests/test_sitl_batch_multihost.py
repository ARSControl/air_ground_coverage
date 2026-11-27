"""Multi-host SITL batch: replay inputs, command construction, CPU layout (no network)."""

from dataclasses import replace
import json
from pathlib import Path
import shlex

import pytest
import yaml

from docker import sitl_batch
from docker import sitl_batch_multihost as mh
from docker.deployment_settings import DeploymentSettings
from docker.sitl_batch_scenarios import generate, mullet_session

HOSTS = mh.Hosts("user@sim", "~/ral_marta", "~/mullet_sitl_sim", "192.168.50.193",
                 "192.168.50.109", domain=77, clock_skew=0.02)
BASE = yaml.safe_load(Path("docker/scenarios/my_scenario2.yaml").read_text())


def _replay_dir(tmp_path, seed=3):
    manifest, starts = generate(seed, BASE)
    source = tmp_path / f"seed_{seed:04d}"
    source.mkdir()
    (source / "scenario.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))
    (source / "mullet_session.yaml").write_text(mullet_session(starts, domain=42))
    return manifest, starts


def test_replay_changes_only_clock_skew_command_age_and_domain(tmp_path):
    original, starts = _replay_dir(tmp_path)
    manifest, session = mh.seed_inputs(3, replay_from=tmp_path, base_manifest=BASE, hosts=HOSTS)
    assert manifest["time"].pop("max_clock_skew_s") == 0.02
    assert manifest["time"].pop("observed_command_max_age_s") == 1.0
    assert manifest == original
    assert session == mullet_session(starts, domain=77)
    assert DeploymentSettings.from_manifest(
        mh.seed_inputs(3, replay_from=tmp_path, base_manifest=BASE, hosts=HOSTS)[0]
    ).clock_skew == 0.02


def test_observed_command_max_age_comes_from_hosts(tmp_path):
    _replay_dir(tmp_path)
    manifest, _ = mh.seed_inputs(3, replay_from=tmp_path, base_manifest=BASE,
                                 hosts=replace(HOSTS, observed_command_max_age=0.5))
    assert manifest["time"]["observed_command_max_age_s"] == 0.5


def test_cli_default_observed_command_max_age():
    assert mh.Hosts("a", "b", "c", "d", "e").observed_command_max_age == 1.0


def test_generated_inputs_match_replayed_inputs(tmp_path):
    _replay_dir(tmp_path)
    assert mh.seed_inputs(3, replay_from=None, base_manifest=BASE, hosts=HOSTS) == \
        mh.seed_inputs(3, replay_from=tmp_path, base_manifest=BASE, hosts=HOSTS)


def test_laptop_compose_uses_dds_override_and_robot_interface(tmp_path):
    cmd = mh.laptop_compose("up", "-d", "central")
    assert cmd[:7] == ["docker", "compose", "-f", "docker/compose.yaml", "-f",
                       "docker/compose.dds.yaml", "-p"]
    env = mh.laptop_env(HOSTS, tmp_path / "s.yaml")
    assert env["MFGP_DDS_INTERFACE"] == "192.168.50.193"
    assert env["ROS_DOMAIN_ID"] == "77" and env["ENABLE_COMMANDS"] == "0"


def test_agent_compose_runs_in_remote_repo_with_sim_interface():
    body = mh.agent_compose(HOSTS, "uav_2", "~/ral_marta/out/scenario.yaml", "up", "-d", "agent",
                            motion=True)
    assert body.startswith('cd "$HOME"/ral_marta && env MFGP_SCENARIO_FILE="$HOME"/ral_marta/out/')
    words = shlex.split(body.split("&& ", 1)[1].replace('"$HOME"/', "/home/x/"))
    assert "MFGP_DDS_INTERFACE=192.168.50.109" in words and "VEHICLE_ID=uav_2" in words
    assert "ENABLE_COMMANDS=1" in words and "ROS_DOMAIN_ID=77" in words
    i = words.index("compose")
    assert words[i:i + 6] == ["compose", "-f", "docker/compose.drone.yaml", "-f",
                              "docker/compose.drone.dds.yaml", "-p"]
    assert words[i + 6] == "mfgp_mhbatch_uav_2"
    off = mh.agent_compose(HOSTS, "uav_2", "/x.yaml", "down")
    assert "ENABLE_COMMANDS=0" in shlex.split(off.split("&& ", 1)[1])


def test_ssh_is_non_interactive():
    cmd = mh.ssh(HOSTS, "echo ok")
    assert cmd[:2] == ["ssh", "-T"] and "BatchMode=yes" in cmd and cmd[-2:] == ["user@sim", "echo ok"]


def test_cpusets_are_disjoint_and_leave_sim_p_cores_free():
    sim = {k: set(mh._cpu_list(v)) for k, v in mh.SIM_CPUSETS.items()}
    for a in sim:
        for b in sim:
            assert a == b or not sim[a] & sim[b]
    assert not set().union(*sim.values()) & set(range(8))
    assert mh._cpu_list("8-10,20") == [8, 9, 10, 20]
    assert set(mh.SIM_CPUSETS) == {*mh.VEHICLES, "simulator"}


def test_sitl_batch_routes_sim_host_to_multihost(monkeypatch):
    seen = {}
    monkeypatch.setattr(mh, "main", lambda argv: seen.setdefault("argv", argv) and 0)
    sitl_batch.main(["--sim-host", "u@h", "--seeds", "1"])
    assert seen["argv"] == ["--sim-host", "u@h", "--seeds", "1"]


@pytest.mark.parametrize("domain", ["0", "42"])
def test_shared_domains_are_refused(domain):
    with pytest.raises(SystemExit):
        mh.main(["--sim-host", "u@h", "--sim-ip", "1.1.1.1", "--laptop-ip", "1.1.1.2",
                 "--seeds", "1", "--domain", domain, "--check"])


def test_replay_seeds_of_the_single_host_batch_are_unchanged():
    root = Path("output/sitl/batch/batch20_900s")
    if not root.is_dir():
        pytest.skip("single-host batch outputs not present")
    base = yaml.safe_load(Path(json.loads((root / "batch.json").read_text())["base_scenario"]).read_text())
    for seed in (1, 2, 4, 9, 11):
        replay, _ = mh.seed_inputs(seed, replay_from=root, base_manifest=base, hosts=HOSTS)
        generated, _ = mh.seed_inputs(seed, replay_from=None, base_manifest=base, hosts=HOSTS)
        assert replay == generated
