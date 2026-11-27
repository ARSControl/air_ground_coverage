# Multi-host SITL batch

In this setup the laptop runs only what the field laptop runs: the `central`
and `frame-registry` services, takeoff, the mission runner and the recorder.
A second machine (the sim host, currently `jeff`) stands in for the drones. It
runs the headless MULLET simulator and one MFGP agent per vehicle. ROS 2
traffic crosses one Wi-Fi hop, as in the field:

```
laptop ──Wi-Fi── mullnet router ──Ethernet (USB adapter)── jeff
192.168.50.193                                        192.168.50.109
```

Runner: `docker/sitl_batch.py --sim-host ...` (implementation in
`docker/sitl_batch_multihost.py`).

## One-time setup (done 2026-11-25)

- **jeff `~/ral_marta`:** same source as this laptop. The preflight compares the
  image source hash and the compose/DDS files.
- **jeff `~/mullet_sitl_sim`:** an rsync copy of this laptop's simulator tree.
  The workspace is built (`ws/install`).
- **jeff `~/mullet_sitl_sim/docker-compose.override.yml`:** keeps the
  simulator's DDS on mullnet (`MFGP_DDS_INTERFACE=192.168.50.109`). git ignores
  it, and `run.sh` loads it automatically. Delete it to restore defaults.
- **Images:** `mfgp-deployment:local` and `ghcr.io/skymule-ai/px4-sitl:v1.17.0`
  exist on both hosts.
- **SSH:** key login from this laptop to `ars-admin@192.168.50.109`.

## Before each session

1. Connect the laptop to the `mullnet` Wi-Fi (`192.168.50.193`). The cable to
   the university network can stay connected: DDS is restricted to mullnet.
2. Check that jeff's USB-Ethernet adapter is on mullnet (`192.168.50.109`).
3. Turn off Wi-Fi power saving. It turns itself back on after every
   reconnection:

   ```bash
   sudo iw dev wlp0s20f3 set power_save off
   ```

4. Run the preflight. It only reads, on both hosts:

   ```bash
   .venv/bin/python docker/sitl_batch.py \
     --sim-host ars-admin@192.168.50.109 --sim-ip 192.168.50.109 --laptop-ip 192.168.50.193 \
     --seeds 1 2 4 9 11 --replay-from output/sitl/batch/batch20_900s --check
   ```

   Every line must read `[ok]`. It checks:
   - SSH access and the robot-network addresses and route on both hosts
   - Wi-Fi power saving is off
   - identical image source and compose/DDS files on both hosts
   - the simulator DDS override and its built workspace
   - no leftover MFGP or MULLET containers
   - both clocks synchronized by NTP, with a measured offset at most half the
     tolerance
   - the replay inputs exist
   - free disk space

## The 5-run batch

These 5 seeds from `batch20_900s` span its final-coverage range: 11 (0.28),
2 (0.36), 4 (0.49), 9 (0.61) and 1 (0.76). Each run is 900 s, as in the
single-host batch.

```bash
.venv/bin/python docker/sitl_batch.py \
  --sim-host ars-admin@192.168.50.109 --sim-ip 192.168.50.109 --laptop-ip 192.168.50.193 \
  --seeds 1 2 4 9 11 --duration 900 \
  --replay-from output/sitl/batch/batch20_900s --batch-name mh_batch5_900s
```

- **Duration:** about 18–20 min per seed, so about 1 h 40 min in total. The
  breakdown is simulator start ~1 min, takeoff ~1–2 min, mission 15 min, then
  stop and analysis. The runner runs the preflight itself first and stops if
  any check fails.
- **Replay:** each seed uses the scenario and MULLET session of the single-host
  run. Only `time.max_clock_skew_s: 0.02`,
  `time.observed_command_max_age_s: 1.0` and ROS domain 77 are changed. The
  second key lets the laptop's mission-health check tolerate Wi-Fi stalls of up
  to 1 s in the commands it observes (the single-host limit, 0.25 s, aborted
  the first 900 s attempt at 20 s).
- **Monitoring:** `tail -f output/multihost_sitl/batch/mh_batch5_900s/seed_0001/runner.log`
  (use the current seed's folder).
- **Aborting:** Ctrl-C, then clean up both hosts. This only stops our
  containers and the simulator:

  ```bash
  .venv/bin/python docker/sitl_batch.py --sim-host ars-admin@192.168.50.109 \
    --sim-ip 192.168.50.109 --laptop-ip 192.168.50.193 --stop
  ```

## Outputs

Each seed's folder is `output/multihost_sitl/batch/<name>/seed_XXXX/` and has
the same files as the single-host batch:
- `mission.*`, `summary.json`, `metrics.npz`, `timing_cycles.csv`
- figures: `run_overview.png`, `coverage_metrics.png`, `timing_cycles.png`

It also has these multi-host files:

| File | Contents |
|---|---|
| `clock_offset.json` | Offset of the sim clock minus the laptop clock, measured before takeoff and after the mission. |
| `docker_stats.jsonl` | Per-container CPU on both hosts (`host`: `laptop` or `sim`). |
| `sim_host_load.jsonl` | jeff's total CPU use, load, clocks and temperature. jeff is shared, so this records contention from other users. |
| `cpu_clock.jsonl` | The laptop's central-core clocks and temperature. |

The pooled summary is written automatically at the end. Paper figures, for
comparison with `output/sitl/batch/batch20_900s/paper/`:

```bash
.venv/bin/python -m evaluation.plot_sitl_batch_publication \
  output/multihost_sitl/batch/mh_batch5_900s --output-dir output/multihost_sitl/batch/mh_batch5_900s/paper
```

## Core layout

| Host | Container | Cores |
|---|---|---|
| Laptop (Core Ultra 7 255H) | central | 0,1 |
| Laptop | frame-registry, recorder | 2 |
| jeff (Core Ultra 9 285K) | agents uav_1–uav_4 | 16, 17, 18, 19 (one E-core each) |
| jeff | simulator | 8–15, 20–23 (E-cores) |

jeff's P-cores (0–7) are left to other users. Pinning keeps our containers off
those cores, but it cannot remove all contention: memory bandwidth and heat are
shared, and `sim_host_load.jsonl` records them.

## What this does and does not test

It tests:
- ROS 2 discovery and traffic across hosts over one Wi-Fi hop
- the clock offset between hosts (handled by `time.max_clock_skew_s`; see
  `docs/mathematical_formulation.md`)
- network delay and stalls
- the field service split

It does not test:
- four independent radios
- range and outdoor interference
- ARM64 timing on the Jetsons
- real sensors and flight

In the field, the Jetsons need a synchronized clock as well. With no internet,
the laptop should be their chrony server.
