"""Unattended MFGP SITL batch: headless MULLET + per-drone MFGP containers.

For every seed this script

1. writes a random scenario (``docker.sitl_batch_scenarios``) and the matching
   MULLET 4-X500 session config,
2. starts MULLET headless (no Gazebo GUI, no tmux),
3. starts the laptop stack and one agent compose project per drone with motion
   enabled (commands still require the mission lease), using the same compose
   commands as ``docker/field_tmux.py`` but without interactive prompts,
4. pins every container to dedicated CPU cores (laptop, each robot, simulator),
5. takes off every vehicle through MULLET's takeoff action,
6. runs ``docker.ros_timed_mission`` for the requested duration (HOLD at end),
7. stops the MFGP containers and the MULLET simulator,
8. runs ``evaluation.sitl_batch_analysis`` on the recording.

With ``--sim-host`` the batch runs multi-host instead (see
``docker/sitl_batch_multihost.py``): the simulator and the agents run on the sim
host over SSH, and this laptop runs only the field-laptop services.

SITL only. Never point this at hardware.
"""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from docker import field_tmux  # noqa: E402
from docker.sitl_batch_scenarios import generate, mullet_session  # noqa: E402

MULLET_DIR = Path.home() / "mullet_sitl_sim"
MULLET_SESSION = "config/sessions/mfgp_batch.yaml"
SESSION = "mfgp_batch"
DOMAIN = 42
# Core Ultra 7 255H: cpus 0-5 P-cores, 6-13 E-cores, 14-15 low-power E-cores.
CPUSETS = {
    "central": "0,1",
    "frame-registry": "2",
    "recorder": "2",
    "uav_1": "10",
    "uav_2": "11",
    "uav_3": "12",
    "uav_4": "13",
    "simulator": "3-9,14,15",
}
BLAS_THREADS = {"laptop": "1", "drone": "1"}  # matches Dockerfile.hardware


class Run:
    def __init__(self, run_dir):
        self.dir = run_dir
        self.log_path = run_dir / "runner.log"
        self.phases = {}

    def log(self, text):
        line = f"[{datetime.now().strftime('%H:%M:%S')}] {text}"
        print(line, flush=True)
        with self.log_path.open("a") as stream:
            stream.write(line + "\n")

    def sh(self, command, *, cwd=None, env=None, timeout=600, check=True):
        self.log("$ " + (command if isinstance(command, str) else " ".join(map(str, command))))
        with self.log_path.open("a") as stream:
            result = subprocess.run(command, cwd=cwd, env=env, timeout=timeout, text=True,
                                    stdout=stream, stderr=subprocess.STDOUT,
                                    shell=isinstance(command, str))
        if check and result.returncode != 0:
            raise RuntimeError(f"command failed ({result.returncode}); see {self.log_path}")
        return result.returncode

    def phase(self, name, start):
        self.phases[name] = round(time.monotonic() - start, 1)


def _env(kind):
    env = dict(os.environ)
    env["MFGP_BLAS_THREADS"] = BLAS_THREADS[kind]
    return env


def _container(project, service):
    out = subprocess.run(["docker", "ps", "-q", "--filter", f"label=com.docker.compose.project={project}",
                          "--filter", f"label=com.docker.compose.service={service}"],
                         capture_output=True, text=True, check=True).stdout.split()
    return out


def _pin(run, containers, cpuset):
    for container in containers:
        run.sh(["docker", "update", "--cpuset-cpus", cpuset, container])


def stop_everything(run, config=None):
    """Stop MFGP projects and MULLET; never fails the caller."""
    projects = [f"{SESSION}_laptop", *(f"{SESSION}_uav_{i}" for i in range(1, 5))]
    for project in projects:
        compose = "docker/compose.yaml" if project.endswith("laptop") else "docker/compose.drone.yaml"
        run.sh(["docker", "compose", "-f", compose, "-p", project, "down", "--timeout", "5"],
               cwd=ROOT, env=dict(os.environ, VEHICLE_ID="x"), check=False, timeout=120)
    if (MULLET_DIR / "stop.sh").exists():
        run.sh(["./stop.sh"], cwd=MULLET_DIR, check=False, timeout=180)


def _clock_and_temperature():
    """Current clock (MHz) of the central node's cores and CPU package temperature (C)."""
    values = {}
    for cpu in CPUSETS["central"].split(","):
        try:
            khz = Path(f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/scaling_cur_freq").read_text()
            values[f"cpu{cpu}_mhz"] = int(khz) / 1000.0
        except OSError:
            pass
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            if (zone / "type").read_text().strip() == "x86_pkg_temp":
                values["package_temp_c"] = int((zone / "temp").read_text()) / 1000.0
        except OSError:
            pass
    return values


def _stats_sampler(run, stop_event, period=5.0):
    path = run.dir / "docker_stats.jsonl"
    while not stop_event.is_set():
        result = subprocess.run(["docker", "stats", "--no-stream", "--format", "{{json .}}"],
                                capture_output=True, text=True)
        stamp = time.time()
        with path.open("a") as stream:
            for line in result.stdout.splitlines():
                if line.strip():
                    stream.write(json.dumps(dict(time=stamp, **json.loads(line))) + "\n")
        with (run.dir / "cpu_clock.jsonl").open("a") as stream:
            stream.write(json.dumps(dict(time=stamp, **_clock_and_temperature())) + "\n")
        stop_event.wait(period)


def run_one(seed, batch_dir, *, duration, base_manifest):
    run_dir = batch_dir / f"seed_{seed:04d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    run = Run(run_dir)
    status = dict(seed=seed, success=False, started=datetime.now(timezone.utc).isoformat())
    stop_event = threading.Event()
    sampler = None
    try:
        manifest, starts = generate(seed, base_manifest)
        scenario_path = run_dir / "scenario.yaml"
        scenario_path.write_text("# Generated by docker/sitl_batch.py\n" + yaml.safe_dump(manifest, sort_keys=False))
        session_text = mullet_session(starts, domain=DOMAIN)
        (run_dir / "mullet_session.yaml").write_text(session_text)
        (MULLET_DIR / MULLET_SESSION).write_text(session_text)
        hosts_path = run_dir / "field_hosts.json"
        hosts_path.write_text(json.dumps(dict(
            mode="sitl", session=SESSION, domain=DOMAIN, scenario=str(scenario_path),
            image="mfgp-deployment:local", laptop={},
            drones=[{"vehicle": v["id"]} for v in manifest["vehicles"]]), indent=2))
        config = field_tmux.load(hosts_path, None)
        laptop, drones = config["laptop"], config["drones"]
        run.log(f"seed {seed}: starts {starts}")

        stop_everything(run)
        t = time.monotonic()
        run.sh(["./run.sh", "--headless", "--config", MULLET_SESSION, "--domain", str(DOMAIN)],
               cwd=MULLET_DIR, timeout=420)
        _pin(run, ["mullet_px4_sitl"], CPUSETS["simulator"])
        run.phase("mullet_start_s", t)

        t = time.monotonic()
        run.sh(field_tmux.host_command(laptop, ["up", "--force-recreate"]), env=_env("laptop"))
        for drone in drones:
            run.sh(field_tmux.host_command(drone, ["up", "--motion", "--force-recreate"]),
                   env=_env("drone"))
        _pin(run, _container(f"{SESSION}_laptop", "central"), CPUSETS["central"])
        _pin(run, _container(f"{SESSION}_laptop", "frame-registry"), CPUSETS["frame-registry"])
        for drone in drones:
            _pin(run, _container(f"{SESSION}_{drone['vehicle']}", "agent"), CPUSETS[drone["vehicle"]])
        run.phase("mfgp_start_s", t)

        t = time.monotonic()
        for drone in drones:
            result = subprocess.run(field_tmux.host_command(drone, ["takeoff", "--plan"]),
                                    capture_output=True, text=True, timeout=120, check=True)
            plan = result.stdout.strip().splitlines()[-1]
            run.log(f"takeoff {drone['vehicle']}: {plan}")
            for attempt in range(3):
                # PX4 may not accept arming for a few seconds after the first heartbeat.
                code = run.sh(field_tmux.host_command(drone, ["takeoff", "--expected", plan]),
                              timeout=180, check=attempt == 2)
                if code == 0:
                    break
                time.sleep(10)
        run.phase("takeoff_s", t)

        sampler = threading.Thread(target=_stats_sampler, args=(run, stop_event), daemon=True)
        sampler.start()
        artifact = "/artifacts/" + str(run_dir.relative_to(ROOT / "output" / "sitl")) + "/mission.json"
        t = time.monotonic()
        mission = subprocess.Popen(
            field_tmux.host_command(laptop, ["mission", "--duration", str(duration),
                                             "--ready-timeout", "120", "--output", artifact,
                                             "--final-target-only"]),
            stdout=(run_dir / "mission_stdout.log").open("w"), stderr=subprocess.STDOUT,
            env=_env("laptop"), text=True)
        pinned = False
        while mission.poll() is None:
            if not pinned:
                recorder = _container(f"{SESSION}_laptop", "mission")
                if recorder:
                    _pin(run, recorder, CPUSETS["recorder"])
                    pinned = True
            time.sleep(1.0)
        run.phase("mission_s", t)
        status["mission_exit_code"] = mission.returncode
        run.log(f"mission exit code {mission.returncode}")
    except Exception as exc:  # noqa: BLE001 - recorded, batch continues
        status["error"] = f"{type(exc).__name__}: {exc}"
        run.log("FAILED: " + status["error"])
    finally:
        stop_event.set()
        if sampler is not None:
            sampler.join(timeout=15)
        stop_everything(run)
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
    status["phases_s"] = run.phases
    status["finished"] = datetime.now(timezone.utc).isoformat()
    (run_dir / "status.json").write_text(json.dumps(status, indent=2) + "\n")
    return status


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if any(a == "--sim-host" or a.startswith("--sim-host=") for a in argv):
        # Multi-host mode: simulator and agents on --sim-host, field-laptop services here.
        from docker.sitl_batch_multihost import main as multihost_main

        return multihost_main(argv)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, nargs="+", required=True)
    parser.add_argument("--duration", type=float, default=300.0)
    parser.add_argument("--batch-name", default=None)
    parser.add_argument("--base-scenario", type=Path, default=ROOT / "docker/scenarios/my_scenario2.yaml")
    parser.add_argument("--build", action="store_true", help="rebuild mfgp-deployment:local first")
    args = parser.parse_args(argv)
    if not 0 < args.duration <= 3600:
        parser.error("duration must be in (0, 3600]")
    name = args.batch_name or datetime.now().strftime("batch_%Y%m%dT%H%M%S")
    batch_root = ROOT / "output" / "sitl" / "batch"
    if not batch_root.is_dir():
        # output/sitl is created by root-owned containers; create a user-owned subfolder.
        (ROOT / "output" / "sitl").mkdir(parents=True, exist_ok=True)
        subprocess.run(["docker", "run", "--rm", "--network", "none", "--entrypoint", "/bin/bash",
                        "-v", f"{ROOT / 'output' / 'sitl'}:/artifacts", "mfgp-deployment:local",
                        "-c", f"mkdir -p /artifacts/batch && chown {os.getuid()}:{os.getgid()} /artifacts/batch"],
                       check=True)
    batch_dir = batch_root / name
    batch_dir.mkdir(parents=True, exist_ok=True)
    base_manifest = yaml.safe_load(args.base_scenario.read_text())
    (batch_dir / "batch.json").write_text(json.dumps(dict(
        seeds=args.seeds, duration_s=args.duration, base_scenario=str(args.base_scenario),
        cpusets=CPUSETS, blas_threads=BLAS_THREADS), indent=2) + "\n")
    if args.build:
        subprocess.run(["docker", "compose", "-f", "docker/compose.yaml", "build", "central"],
                       cwd=ROOT, check=True)
    results = []
    for seed in args.seeds:
        results.append(run_one(seed, batch_dir, duration=args.duration, base_manifest=base_manifest))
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
