"""Multi-host unattended MFGP SITL batch (field split over a real network).

The laptop running this script runs only what the field laptop runs: the
``central`` and ``frame-registry`` services, the takeoff/mission tools and the
recorder. A second host (``--sim-host``) stands in for the drones: it runs the
headless MULLET simulator and one MFGP agent compose project per vehicle,
started over SSH. Both sides restrict Fast DDS to the robot-network interface
(``docker/compose.dds.yaml``, ``docker/compose.drone.dds.yaml`` and the
simulator's ``docker-compose.override.yml``).

For every seed this script

1. takes the scenario and MULLET session of that seed from ``--replay-from``
   (or generates them as the single-host batch does), sets
   ``time.max_clock_skew_s``, ``time.observed_command_max_age_s`` and the ROS
   domain, and copies them to the sim host,
2. stops any previous run on both hosts, starts MULLET headless on the sim host,
3. starts the laptop stack and the agents (motion enabled; commands still need
   the mission lease) and pins every container to fixed cores on its host,
4. measures the clock offset between the hosts, takes off every vehicle,
5. runs ``docker.ros_timed_mission`` on the laptop (HOLD at the end) while
   sampling container CPU, CPU clocks and host load on both hosts,
6. measures the clock offset again, stops both hosts and runs the per-run
   analysis of the single-host batch.

``--check`` runs only the preflight checks. SITL only; never point this at
hardware.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shlex
import socket
import statistics
import struct
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from docker.deployment_settings import (  # noqa: E402
    clock_skew_from_manifest,
    observed_command_max_age_from_manifest,
)
from docker.sitl_batch import Run, _clock_and_temperature  # noqa: E402
from docker.sitl_batch_scenarios import generate, mullet_session  # noqa: E402

SESSION = "mfgp_mhbatch"
OUTPUT = ROOT / "output" / "multihost_sitl"
MULLET_SESSION = "config/sessions/mfgp_batch.yaml"
VEHICLES = ("uav_1", "uav_2", "uav_3", "uav_4")
# Laptop (Core Ultra 7 255H): same cores as the single-host batch; the simulator
# no longer runs here.
LAPTOP_CPUSETS = {"central": "0,1", "frame-registry": "2", "recorder": "2"}
# Sim host "jeff" (Core Ultra 9 285K): cpus 0-7 P-cores, 8-23 E-cores. Robots get
# one E-core each like the single-host batch; the simulator gets 12 E-cores. The
# P-cores are left to other users of this shared machine.
SIM_CPUSETS = {"uav_1": "16", "uav_2": "17", "uav_3": "18", "uav_4": "19",
               "simulator": "8-15,20-23"}
BLAS_THREADS = "1"
CLOCK_PORT = 41234
SAMPLE_PERIOD_S = 5.0
SIM_PROBE = r"""
import json, os, time
def stat():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    return v[3] + v[4], sum(v)
i0, t0 = stat(); time.sleep(0.5); i1, t1 = stat()
out = dict(time=time.time(), busy_percent=100.0 * (1 - (i1 - i0) / max(1, t1 - t0)),
           loadavg=os.getloadavg()[0])
for cpu in CPUS:
    try:
        out[f'cpu{cpu}_mhz'] = int(open(f'/sys/devices/system/cpu/cpu{cpu}/cpufreq/scaling_cur_freq').read()) / 1000
    except OSError:
        pass
for zone in os.listdir('/sys/class/thermal'):
    try:
        if open(f'/sys/class/thermal/{zone}/type').read().strip() == 'x86_pkg_temp':
            out['package_temp_c'] = int(open(f'/sys/class/thermal/{zone}/temp').read()) / 1000
    except OSError:
        pass
print(json.dumps(out))
"""


@dataclass(frozen=True)
class Hosts:
    sim_host: str              # SSH destination, e.g. ars-admin@192.168.50.109
    sim_repo: str              # this repository on the sim host
    sim_mullet: str            # mullet_sitl_sim on the sim host
    laptop_ip: str             # laptop address on the robot network
    sim_ip: str                # sim-host address on the robot network
    domain: int = 77
    clock_skew: float = 0.02
    observed_command_max_age: float = 1.0
    image: str = "mfgp-deployment:local"


def _remote_path(path):
    return '"$HOME"/' + shlex.quote(path[2:]) if path.startswith("~/") else shlex.quote(path)


def ssh(hosts, body, *, tty=False):
    return ["ssh", "-tt" if tty else "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
            hosts.sim_host, body]


def laptop_env(hosts, scenario, artifacts=OUTPUT):
    env = dict(os.environ)
    env.update(ROS_DOMAIN_ID=str(hosts.domain), MFGP_DDS_INTERFACE=hosts.laptop_ip,
               MFGP_SCENARIO_FILE=str(scenario), MFGP_IMAGE=hosts.image, ENABLE_COMMANDS="0",
               MFGP_ARTIFACTS_DIR=str(artifacts), MFGP_BLAS_THREADS=BLAS_THREADS)
    return env


def laptop_compose(*args):
    return ["docker", "compose", "-f", "docker/compose.yaml", "-f", "docker/compose.dds.yaml",
            "-p", f"{SESSION}_laptop", *args]


def agent_compose(hosts, vehicle, scenario, *args, motion=False):
    """Shell command run on the sim host for one vehicle's agent project."""
    env = dict(ROS_DOMAIN_ID=str(hosts.domain), MFGP_DDS_INTERFACE=hosts.sim_ip,
               MFGP_SCENARIO_FILE=scenario, MFGP_IMAGE=hosts.image,
               ENABLE_COMMANDS="1" if motion else "0", VEHICLE_ID=vehicle,
               MFGP_BLAS_THREADS=BLAS_THREADS)
    compose = ["docker", "compose", "-f", "docker/compose.drone.yaml",
               "-f", "docker/compose.drone.dds.yaml", "-p", f"{SESSION}_{vehicle}", *args]
    scenario_env = "MFGP_SCENARIO_FILE=" + _remote_path(scenario)
    rest = " ".join(f"{k}={shlex.quote(v)}" for k, v in env.items() if k != "MFGP_SCENARIO_FILE")
    return f"cd {_remote_path(hosts.sim_repo)} && env {scenario_env} {rest} {shlex.join(compose)}"


def seed_inputs(seed, *, replay_from, base_manifest, hosts):
    """Scenario manifest and MULLET session text for one seed on this deployment."""
    if replay_from is not None:
        source = Path(replay_from) / f"seed_{seed:04d}"
        manifest = yaml.safe_load((source / "scenario.yaml").read_text())
        session = (source / "mullet_session.yaml").read_text()
        old = f"ros_domain_id: {manifest_domain(session)}"
        if session.count(old) != 1:
            raise ValueError(f"cannot set the ROS domain in {source / 'mullet_session.yaml'}")
        session = session.replace(old, f"ros_domain_id: {int(hosts.domain)}")
    else:
        manifest, starts = generate(seed, base_manifest)
        session = mullet_session(starts, domain=hosts.domain)
    manifest["time"]["max_clock_skew_s"] = hosts.clock_skew
    if clock_skew_from_manifest(manifest) != hosts.clock_skew:
        raise ValueError("clock skew was not applied")
    # The laptop observes agent commands across the Wi-Fi hop; a single ~0.3 s
    # stall must not abort the mission (agents command PX4 locally on the sim host).
    manifest["time"]["observed_command_max_age_s"] = hosts.observed_command_max_age
    if observed_command_max_age_from_manifest(manifest) != hosts.observed_command_max_age:
        raise ValueError("observed command max age was not applied")
    return manifest, session


def manifest_domain(session_text):
    for line in session_text.splitlines():
        if line.strip().startswith("ros_domain_id:"):
            return int(line.split(":", 1)[1])
    raise ValueError("session has no ros_domain_id")


def measure_clock_offset(hosts, samples=200):
    """NTP-style UDP exchange: (sim clock - laptop clock), from the lowest-delay samples."""
    server = ("import socket,struct,time\n"
              f"s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.bind(({hosts.sim_ip!r},{CLOCK_PORT}))\n"
              "s.settimeout(20)\n"
              "while True:\n"
              "    try: d,a=s.recvfrom(64)\n"
              "    except socket.timeout: break\n"
              "    t=time.time(); s.sendto(d+struct.pack('dd',t,time.time()),a)\n"
              "    if d[:4]==b'STOP': break\n")
    proc = subprocess.Popen(ssh(hosts, "python3 -"), stdin=subprocess.PIPE, text=True,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    proc.stdin.write(server)
    proc.stdin.close()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((hosts.laptop_ip, 0))
    sock.settimeout(0.5)
    rows = []
    try:
        time.sleep(1.5)
        for _ in range(samples):
            t0 = time.time()
            sock.sendto(struct.pack("d", t0), (hosts.sim_ip, CLOCK_PORT))
            try:
                data, _ = sock.recvfrom(64)
            except socket.timeout:
                continue
            t3 = time.time()
            _, t1, t2 = struct.unpack("ddd", data)
            rows.append((((t1 - t0) + (t2 - t3)) / 2.0, t3 - t0))
            time.sleep(0.01)
        sock.sendto(b"STOP....", (hosts.sim_ip, CLOCK_PORT))
    finally:
        sock.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
    if len(rows) < samples // 2:
        raise RuntimeError(f"clock exchange: only {len(rows)}/{samples} replies")
    rows.sort(key=lambda r: r[1])
    best = rows[: max(10, len(rows) // 10)]
    return dict(time=time.time(), samples=len(rows),
                offset_s=statistics.median(r[0] for r in best),
                offset_min_s=min(r[0] for r in best), offset_max_s=max(r[0] for r in best),
                rtt_min_s=rows[0][1], rtt_median_s=statistics.median(r[1] for r in rows))


def _sample_hosts(run, hosts, stop_event):
    """docker stats on both hosts, laptop clocks/temperature and sim-host load."""
    probe = SIM_PROBE.replace("CPUS", repr([int(c) for c in _cpu_list(SIM_CPUSETS["simulator"])][:2]
                                            + [int(SIM_CPUSETS["uav_1"])]))
    while not stop_event.is_set():
        stamp = time.time()
        local = subprocess.run(["docker", "stats", "--no-stream", "--format", "{{json .}}"],
                               capture_output=True, text=True)
        remote = subprocess.run(ssh(hosts, "docker stats --no-stream --format '{{json .}}'"),
                                capture_output=True, text=True, timeout=30)
        sim = subprocess.run(ssh(hosts, "python3 -c " + shlex.quote(probe)),
                             capture_output=True, text=True, timeout=30)
        with (run.dir / "docker_stats.jsonl").open("a") as stream:
            for host, result in (("laptop", local), ("sim", remote)):
                for line in result.stdout.splitlines():
                    if line.strip().startswith("{"):
                        stream.write(json.dumps(dict(time=stamp, host=host, **json.loads(line))) + "\n")
        with (run.dir / "cpu_clock.jsonl").open("a") as stream:
            stream.write(json.dumps(dict(time=stamp, **_clock_and_temperature())) + "\n")
        if sim.stdout.strip().startswith("{"):
            with (run.dir / "sim_host_load.jsonl").open("a") as stream:
                stream.write(sim.stdout.strip().splitlines()[-1] + "\n")
        stop_event.wait(SAMPLE_PERIOD_S)


def _cpu_list(cpuset):
    cpus = []
    for part in cpuset.split(","):
        lo, _, hi = part.partition("-")
        cpus.extend(range(int(lo), int(hi or lo) + 1))
    return cpus


def _local_container(service):
    return subprocess.run(
        ["docker", "ps", "-q", "--filter", f"label=com.docker.compose.project={SESSION}_laptop",
         "--filter", f"label=com.docker.compose.service={service}"],
        capture_output=True, text=True, check=True).stdout.split()


def stop_everything(run, hosts, scenario=None):
    """Stop both hosts' MFGP projects and the simulator; never fails the caller."""
    scenario = scenario or ROOT / "docker/scenarios/sitl_three_drone.yaml"
    run.sh(laptop_compose("down", "--timeout", "5"), cwd=ROOT, env=laptop_env(hosts, scenario),
           check=False, timeout=120)
    for vehicle in VEHICLES:
        run.sh(ssh(hosts, agent_compose(hosts, vehicle, "/dev/null", "down", "--timeout", "5")),
               check=False, timeout=120)
    run.sh(ssh(hosts, f"cd {_remote_path(hosts.sim_mullet)} && ./stop.sh"), check=False, timeout=180)


def run_one(seed, batch_dir, *, duration, hosts, replay_from, base_manifest):
    run_dir = batch_dir / f"seed_{seed:04d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    run = Run(run_dir)
    status = dict(seed=seed, success=False, started=datetime.now(timezone.utc).isoformat(),
                  hosts=hosts.__dict__)
    stop_event = threading.Event()
    sampler = None
    clocks = []
    try:
        manifest, session_text = seed_inputs(seed, replay_from=replay_from,
                                             base_manifest=base_manifest, hosts=hosts)
        scenario_path = run_dir / "scenario.yaml"
        scenario_path.write_text("# multi-host replay, generated by docker/sitl_batch_multihost.py\n"
                                 + yaml.safe_dump(manifest, sort_keys=False))
        (run_dir / "mullet_session.yaml").write_text(session_text)
        remote_dir = f"{hosts.sim_repo.rstrip('/')}/{run_dir.relative_to(ROOT)}"
        remote_scenario = f"{remote_dir}/scenario.yaml"
        run.sh(ssh(hosts, f"mkdir -p {_remote_path(remote_dir)}"))
        run.sh(["scp", "-q", "-o", "BatchMode=yes", str(scenario_path),
                f"{hosts.sim_host}:{remote_scenario.replace('~/', '', 1)}"])
        subprocess.run(ssh(hosts, f"cat > {_remote_path(hosts.sim_mullet)}/{MULLET_SESSION}"),
                       input=session_text, text=True, check=True, timeout=60)
        run.log(f"seed {seed}: scenario {scenario_path} -> {hosts.sim_host}:{remote_scenario}")

        stop_everything(run, hosts, scenario_path)
        t = time.monotonic()
        run.sh(ssh(hosts, f"cd {_remote_path(hosts.sim_mullet)} && ./run.sh "
                          f"--headless --config {MULLET_SESSION} --domain {hosts.domain}"), timeout=420)
        run.sh(ssh(hosts, f"docker update --cpuset-cpus {SIM_CPUSETS['simulator']} mullet_px4_sitl"))
        run.phase("mullet_start_s", t)

        t = time.monotonic()
        env = laptop_env(hosts, scenario_path)
        run.sh(laptop_compose("up", "--no-build", "--no-deps", "-d", "--force-recreate",
                              "central", "frame-registry"), cwd=ROOT, env=env)
        for vehicle in VEHICLES:
            run.sh(ssh(hosts, agent_compose(hosts, vehicle, remote_scenario, "up", "--no-build",
                                            "--no-deps", "-d", "--force-recreate", "agent",
                                            motion=True)), timeout=180)
        for service in ("central", "frame-registry"):
            for container in _local_container(service):
                run.sh(["docker", "update", "--cpuset-cpus", LAPTOP_CPUSETS[service], container])
        for vehicle in VEHICLES:
            run.sh(ssh(hosts, f"docker update --cpuset-cpus {SIM_CPUSETS[vehicle]} "
                              f"{SESSION}_{vehicle}-agent-1"))
        run.phase("mfgp_start_s", t)

        clocks.append(dict(phase="before_takeoff", **measure_clock_offset(hosts)))
        run.log(f"clock offset sim-laptop {clocks[-1]['offset_s'] * 1e3:.2f} ms")
        if abs(clocks[-1]["offset_s"]) > hosts.clock_skew / 2:
            raise RuntimeError(f"clock offset {clocks[-1]['offset_s']:.4f} s exceeds half the "
                               f"tolerance {hosts.clock_skew} s")

        t = time.monotonic()
        for vehicle in VEHICLES:
            exec_args = ("exec", "-T", "agent", "/bin/bash", "/opt/mfgp/docker/entrypoint.sh",
                         "docker.takeoff_action", "--vehicle", vehicle)
            result = subprocess.run(ssh(hosts, agent_compose(hosts, vehicle, remote_scenario,
                                                             *exec_args, "--plan", motion=True)),
                                    capture_output=True, text=True, timeout=120, check=True)
            plan = result.stdout.strip().splitlines()[-1]
            run.log(f"takeoff {vehicle}: {plan}")
            for attempt in range(3):
                code = run.sh(ssh(hosts, agent_compose(hosts, vehicle, remote_scenario, *exec_args,
                                                       "--expected", plan, motion=True)),
                              timeout=180, check=attempt == 2)
                if code == 0:
                    break
                time.sleep(10)
        run.phase("takeoff_s", t)

        sampler = threading.Thread(target=_sample_hosts, args=(run, hosts, stop_event), daemon=True)
        sampler.start()
        artifact = "/artifacts/" + str(run_dir.relative_to(OUTPUT)) + "/mission.json"
        t = time.monotonic()
        mission = subprocess.Popen(
            laptop_compose("run", "--rm", "-T", "--no-deps", "mission", "--duration", str(duration),
                           "--ready-timeout", "120", "--output", artifact, "--final-target-only"),
            cwd=ROOT, stdout=(run_dir / "mission_stdout.log").open("w"),
            stderr=subprocess.STDOUT, env=env, text=True)
        pinned = False
        while mission.poll() is None:
            if not pinned:
                recorder = _local_container("mission")
                if recorder:
                    for container in recorder:
                        run.sh(["docker", "update", "--cpuset-cpus", LAPTOP_CPUSETS["recorder"],
                                container])
                    pinned = True
            time.sleep(1.0)
        run.phase("mission_s", t)
        status["mission_exit_code"] = mission.returncode
        run.log(f"mission exit code {mission.returncode}")
        try:
            clocks.append(dict(phase="after_mission", **measure_clock_offset(hosts)))
        except Exception as exc:  # noqa: BLE001 - recorded only
            run.log(f"clock measurement after mission failed: {exc}")
    except Exception as exc:  # noqa: BLE001 - recorded, batch continues
        status["error"] = f"{type(exc).__name__}: {exc}"
        run.log("FAILED: " + status["error"])
    finally:
        stop_event.set()
        if sampler is not None:
            sampler.join(timeout=60)
        (run_dir / "clock_offset.json").write_text(json.dumps(clocks, indent=2) + "\n")
        stop_everything(run, hosts, run_dir / "scenario.yaml")
    if (run_dir / "mission.final_target.json").exists():
        try:
            from evaluation.sitl_batch_analysis import analyze

            summary = analyze(run_dir)
            status["analysis"] = dict(
                final_locational_cost=summary["final_locational_cost"],
                final_coverage_effectiveness=summary["final_coverage_effectiveness"],
                mission_success=(summary.get("mission") or {}).get("success"),
            )
            status["success"] = status.get("mission_exit_code") == 0
        except Exception as exc:  # noqa: BLE001
            status["analysis_error"] = f"{type(exc).__name__}: {exc}"
            run.log("ANALYSIS FAILED: " + status["analysis_error"])
    status["clock_offset"] = clocks
    status["phases_s"] = run.phases
    status["finished"] = datetime.now(timezone.utc).isoformat()
    (run_dir / "status.json").write_text(json.dumps(status, indent=2) + "\n")
    return status


# ----------------------------------------------------------------------------- preflight

def _local(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, shell=isinstance(cmd, str))


def _remote(hosts, body, timeout=60):
    return subprocess.run(ssh(hosts, body), capture_output=True, text=True, timeout=timeout)


SOURCE_HASH = ("cd /opt/mfgp && find src docker -name '*.py' -o -name '*.yaml' -o -name '*.xml' "
               "| grep -v __pycache__ | LC_ALL=C sort | xargs md5sum | md5sum | cut -c1-32")
HOST_FILES = ("docker/compose.yaml", "docker/compose.dds.yaml", "docker/compose.drone.yaml",
              "docker/compose.drone.dds.yaml", "docker/fastdds_interface.xml")


def preflight(hosts, *, seeds, replay_from):
    """Return a list of (ok, check, detail). Read-only on both hosts."""
    checks = []

    def add(ok, name, detail=""):
        checks.append((bool(ok), name, detail))

    r = _remote(hosts, "echo ok")
    add(r.stdout.strip() == "ok", "ssh to sim host (key, BatchMode)", r.stderr.strip()[:200])
    if r.stdout.strip() != "ok":
        return checks
    addrs = _local("ip -4 -o addr show").stdout
    add(f" {hosts.laptop_ip}/" in addrs, f"laptop has robot-network address {hosts.laptop_ip}")
    iface = next((line.split()[1] for line in addrs.splitlines() if f" {hosts.laptop_ip}/" in line), "")
    route = _local(["ip", "route", "get", hosts.sim_ip]).stdout
    add(f"dev {iface} " in route, f"route to {hosts.sim_ip} uses {iface or '?'}", route.strip()[:120])
    if iface:
        ps = _local(["iw", "dev", iface, "get", "power_save"])
        if ps.returncode == 0:
            add("off" in ps.stdout, f"Wi-Fi power saving off on {iface}",
                ps.stdout.strip() + ("" if "off" in ps.stdout
                                 else f" -> run: sudo iw dev {iface} set power_save off"))
    r = _remote(hosts, "ip -4 -o addr show")
    add(f" {hosts.sim_ip}/" in r.stdout, f"sim host has robot-network address {hosts.sim_ip}")
    local_hash = _local(["docker", "run", "--rm", "--entrypoint", "bash", hosts.image, "-c",
                         SOURCE_HASH]).stdout.strip()
    remote_hash = _remote(hosts, f"docker run --rm --entrypoint bash {hosts.image} -c "
                                 + shlex.quote(SOURCE_HASH), timeout=120).stdout.strip()
    add(local_hash and local_hash == remote_hash, f"image {hosts.image} source identical on both hosts",
        f"laptop {local_hash or '-'} / sim {remote_hash or '-'}")
    local_files = _local(["md5sum", *HOST_FILES]).stdout
    remote_files = _remote(hosts, f"cd {_remote_path(hosts.sim_repo)} && md5sum {' '.join(HOST_FILES)}").stdout
    add(local_files and local_files == remote_files, "compose and DDS files identical on both hosts")
    override = _remote(hosts, f"cat {_remote_path(hosts.sim_mullet)}/docker-compose.override.yml").stdout
    add(f"MFGP_DDS_INTERFACE={hosts.sim_ip}" in override and "FASTRTPS_DEFAULT_PROFILES_FILE" in override,
        "simulator DDS override present with the sim-host address")
    r = _remote(hosts, f"test -d {_remote_path(hosts.sim_mullet)}/ws/install/mullet_core && echo ok")
    add(r.stdout.strip() == "ok", "simulator workspace built (ws/install/mullet_core)")
    running = _local(["docker", "ps", "--format", "{{.Names}}"]).stdout.split()
    remote_running = _remote(hosts, "docker ps --format '{{.Names}}'").stdout.split()
    ours = [n for n in running if n.startswith(("mfgp_", "mullet_"))]
    theirs = [n for n in remote_running if n.startswith(("mfgp_", "mullet_"))]
    add(not ours and not theirs, "no MFGP/MULLET containers already running",
        f"laptop {ours} / sim {theirs}")
    for host, cmd in (("laptop", _local("timedatectl show -p NTPSynchronized --value").stdout),
                      ("sim", _remote(hosts, "timedatectl show -p NTPSynchronized --value").stdout)):
        add(cmd.strip() == "yes", f"{host} clock NTP-synchronized")
    try:
        clock = measure_clock_offset(hosts, samples=100)
        add(abs(clock["offset_s"]) <= hosts.clock_skew / 2,
            f"clock offset within half the tolerance ({hosts.clock_skew} s)",
            f"{clock['offset_s'] * 1e3:.2f} ms, rtt min {clock['rtt_min_s'] * 1e3:.2f} ms")
    except Exception as exc:  # noqa: BLE001
        add(False, "clock offset measurement", str(exc))
    if replay_from is not None:
        missing = [s for s in seeds if not (Path(replay_from) / f"seed_{s:04d}" / "scenario.yaml").exists()
                   or not (Path(replay_from) / f"seed_{s:04d}" / "mullet_session.yaml").exists()]
        add(not missing, f"replay inputs present in {replay_from}", f"missing seeds {missing}")
    free = os.statvfs(ROOT / "output")
    add(free.f_bavail * free.f_frsize > 5e9, "laptop has > 5 GB free in output/")
    return checks


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sim-host", required=True, help="SSH destination of the sim host")
    parser.add_argument("--sim-ip", required=True, help="sim-host address on the robot network")
    parser.add_argument("--laptop-ip", required=True, help="laptop address on the robot network")
    parser.add_argument("--sim-repo", default="~/ral_marta")
    parser.add_argument("--sim-mullet", default="~/mullet_sitl_sim")
    parser.add_argument("--domain", type=int, default=77)
    parser.add_argument("--clock-skew", type=float, default=0.02,
                        help="time.max_clock_skew_s written into every scenario")
    parser.add_argument("--observed-command-max-age", type=float, default=1.0,
                        help="time.observed_command_max_age_s written into every scenario")
    parser.add_argument("--seeds", type=int, nargs="+", default=[])
    parser.add_argument("--duration", type=float, default=900.0)
    parser.add_argument("--replay-from", type=Path, default=None,
                        help="single-host batch directory whose seed scenarios/sessions to replay")
    parser.add_argument("--base-scenario", type=Path, default=ROOT / "docker/scenarios/my_scenario2.yaml")
    parser.add_argument("--batch-name", default=None)
    parser.add_argument("--check", action="store_true", help="run the preflight checks only")
    parser.add_argument("--skip-preflight", action="store_true")
    parser.add_argument("--stop", action="store_true",
                        help="stop our containers and the simulator on both hosts, then exit")
    args = parser.parse_args(argv)
    if not args.seeds and not args.stop:
        parser.error("--seeds is required")
    if not 0 < args.duration <= 3600:
        parser.error("duration must be in (0, 3600]")
    if not 0 <= args.domain <= 232 or args.domain in (0, 42):
        parser.error("use a dedicated ROS domain (not 0 or 42)")
    hosts = Hosts(args.sim_host, args.sim_repo, args.sim_mullet, args.laptop_ip, args.sim_ip,
                  args.domain, args.clock_skew, args.observed_command_max_age)
    if args.stop:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        stop_everything(Run(OUTPUT), hosts)
        return 0
    if not args.skip_preflight or args.check:
        checks = preflight(hosts, seeds=args.seeds, replay_from=args.replay_from)
        for ok, name, detail in checks:
            print(f"[{'ok' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
        if args.check or not all(ok for ok, _, _ in checks):
            return 0 if all(ok for ok, _, _ in checks) else 1
    name = args.batch_name or datetime.now().strftime("mh_batch_%Y%m%dT%H%M%S")
    batch_dir = OUTPUT / "batch" / name
    batch_dir.mkdir(parents=True, exist_ok=True)
    base_manifest = yaml.safe_load(args.base_scenario.read_text())
    (batch_dir / "batch.json").write_text(json.dumps(dict(
        mode="multihost", seeds=args.seeds, duration_s=args.duration,
        replay_from=None if args.replay_from is None else str(args.replay_from),
        base_scenario=str(args.base_scenario), hosts=hosts.__dict__,
        laptop_cpusets=LAPTOP_CPUSETS, sim_cpusets=SIM_CPUSETS, blas_threads=BLAS_THREADS,
        git_revision=_local(["git", "-C", str(ROOT), "rev-parse", "HEAD"]).stdout.strip(),
        git_dirty=bool(_local(["git", "-C", str(ROOT), "status", "--porcelain", "--untracked-files=no"]).stdout.strip()),
    ), indent=2) + "\n")
    results = []
    for seed in args.seeds:
        results.append(run_one(seed, batch_dir, duration=args.duration, hosts=hosts,
                               replay_from=args.replay_from, base_manifest=base_manifest))
        (batch_dir / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    try:
        from evaluation.sitl_batch_summary import main as pool

        pool([str(batch_dir)])
    except Exception as exc:  # noqa: BLE001 - per-run results are already saved
        print(f"pooled batch summary failed: {type(exc).__name__}: {exc}")
    failed = [r["seed"] for r in results if not r["success"]]
    print(f"batch {name}: {len(results) - len(failed)}/{len(results)} succeeded; failed seeds {failed}")
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
