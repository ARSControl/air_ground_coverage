# Field terminal

Run this Python launcher on the laptop. It uses existing `deploy.py` settings;
it does not initialize hosts or change their saved domain, identity, or scenario.
Install tmux and an SSH client on the laptop. Prepare SSH keys or an SSH agent,
connect to each host once to verify its host key, and use SSH aliases for custom
ports. Host-key checking remains enabled. Password prompts are supported but
repeat across checks and actions.

Copy `docker/field_hosts.example.json` to `docker/field_hosts.local.json` and
edit SSH destinations, vehicle IDs and repository paths. The default has three
drones, each at `~/air_ground_coverage`. Initialize every deployment for domain
0, with the same scenario and source revision. Build/smoke-test the images first.
MULLET must already be configured separately for the same domain and identities.

```bash
python3 docker/field_tmux.py --config docker/field_hosts.local.json layout
python3 docker/field_tmux.py --config docker/field_hosts.local.json start
```

Startup checks SSH/repository access, Docker/Compose, saved roles, domain 0,
scenario file hashes and Git revisions, then runs deployment validation. Git
revision equality does not prove uncommitted source changes match. It prints the
host list and asks for `yes` before starting services with commands disabled.
Failures stop the action; hosts already started remain running, with no automatic
rollback. Correct the error and retry. This is not a live DDS discovery check.

The `laptop` window has service logs and an operator menu. The `drones` window
has tiled SSH log panes titled by vehicle ID. Ctrl-C exits a log follower into a
shell; it does not stop services. Use Ctrl-b n to change windows, Ctrl-b arrow to
change panes and Ctrl-b d to detach. Restarting `start` attaches to an existing
session without restarting services or changing its host selection. Exit that
session before changing its layout/configuration. Do not run two launchers for
the same team simultaneously.

The operator menu provides:

- `check`: read-only readiness check and uniquely named recording.
- `motion`: checks configurations, asks for confirmation that vehicles are in
  HOLD, enables commands on selected drones, then checks readiness.
- `mission`: asks for duration, runs readiness, asks for explicit confirmation,
  and runs the existing recorded mission workflow, which requests HOLD at its
  end. Readiness before starting is not a guarantee of flight safety; the mission
  runner performs its own command-enabled/HOLD checks.
- `build`: checks host settings, confirms, builds and smoke-tests each host.
  Recreate deployments afterward to use new images.
- `stop`: confirms vehicles are landed, then stops deployment containers. It
  does not request HOLD or stop MULLET.
- `quit`: leaves the menu; deployment containers remain running.

These actions also work as the final CLI argument in another terminal. Use the
confirmed `takeoff` menu action for takeoff, and existing MULLET controls for manual HOLD and landing. Motion enablement
is not persisted; ordinary deployment `up` disables it again. If an action fails
partway through, inspect each host: some agents may already be command-enabled.

`--drones 2` selects the first two configured hosts for all actions and layout.
It does not change the scenario. Use a scenario configured for the actual team
on every host; omitting a required teammate prevents readiness. Exactly one
aerial vehicle remains required by the existing deployment.

Recordings use the laptop's `output/sitl/` directory in SITL and `output/hardware/` on hardware. Launcher filenames start with `sitl_` or `hardware_` respectively. Closing tmux or
losing SSH does not stop Docker containers. Takeoff uses the existing MULLET ROS 2 action; no landing/HOLD service implementation is added.

## Rehearse the field workflow in SITL

Use the dedicated `docker/field_hosts.sitl.json` profile. It defaults to domain
42, the three-drone two-obstacle scenario, and vehicle IDs `uav_1`, `uav_2`,
`uav_3`. Edit a copy to match your simulator; relative scenario paths resolve
against this repository root. Unlike hardware mode, SITL does not read or alter
`deployment.local.json`. It explicitly sets the image, domain, vehicle and
scenario for every Compose command.

Start your existing MULLET simulator separately with the matching identities
and domain. Stop the previous MFGP SITL stack first (with simulated vehicles
in HOLD/landed), so no duplicate agents or central services share that domain.
Do not stop the MULLET simulator itself.

```bash
python3 docker/field_tmux.py --config docker/field_hosts.sitl.json layout
python3 docker/field_tmux.py --config docker/field_hosts.sitl.json build
python3 docker/field_tmux.py --config docker/field_hosts.sitl.json start
```

`build` confirms, builds the shared SITL image once, and runs its offline smoke
check. It uses the existing compose build context; set `MULLET_INTERFACES_PATH`
if the default interface source checkout is elsewhere. `start` validates every
role and asks before starting with motion disabled. The same operator menu
provides check, motion, mission, build and stop. Use the confirmed takeoff menu action to reach scenario heights in HOLD, then use check,
motion and mission in that order.

The laptop project runs only central and frame-registry. Each simulated drone
runs the same onboard-agent service in its own Compose project, with its own
planner. The default projects are `mfgp_sitl_laptop`, `mfgp_sitl_uav_1`,
`mfgp_sitl_uav_2`, and `mfgp_sitl_uav_3`. Drone panes run local container logs
instead of SSH. Changing the profile session name changes these project names;
stop the previous profile before changing it. Team selection has the same
scenario requirements as hardware mode.

This rehearses the service split, identity checks, flight-state gates,
confirmations, readiness and recording workflow. It does not emulate SSH,
radio loss, multi-host clock skew, ARM64 timing, physical tracking, or actual
sensors. All containers still share one host network and clock. Domain 42 is
the SITL default; hardware remains domain 0. Matching domains across profiles
would allow cross-talk, so keep independent experiments separated.


## Confirmed takeoff and synchronized panes (hardware and SITL)

Rebuild the MFGP image and recreate running agents before using takeoff: the
image must include `docker.takeoff_action`. Ordinary `start` never takes off.
Select `takeoff` in the laptop operator menu, or run:

```bash
python3 docker/field_tmux.py --config docker/field_hosts.sitl.json takeoff
# Hardware: substitute docker/field_hosts.local.json
```

The launcher inspects each **running agent container's mounted scenario**, prints
vehicle, role, namespaced action endpoint and `altitude_m`, then requires `yes`.
It uses those scenario altitudes (normally ground 5 m, aerial 10 m), not separate
hardcoded role values. A changed scenario between preview and execution is
rejected using the confirmed plan and SHA-256. The agent containers supply ROS,
rclpy and mullet_interfaces; no host ROS install is required.

The client uses the ROS 2 Takeoff action through rclpy, equivalent to
`ros2 action send_goal /uav_1/takeoff mullet_interfaces/action/Takeoff
"{altitude_m: 5.0, yaw_rad: 0.0, use_current_yaw: true}" --feedback`.
Using the action API allows rejection, terminal status and `result.success` to
be checked without parsing CLI text. It waits for each drone's successful
completion before sending the next goal. A rejected/failed action stops the
sequence. It does not enable coverage commands or start a mission. MULLET owns
arming/ascent and accepts takeoff only under its own state/telemetry checks.

MULLET interprets altitude above the takeoff point. The existing MFGP altitude
check uses negative local NED z; verify the local origin is consistent with that
reference. No automatic offset conversion was added. A lost connection or
interrupted client is not proof that takeoff was canceled: inspect MULLET state
and use its operator controls. Earlier successful takeoffs are not rolled back.

Drone panes synchronize input by default; laptop/operator panes do not. Disable
it in a profile with `"synchronize_panes": false`, or in the drones window use
Ctrl-b then `:setw synchronize-panes off` (replace off with on to restore).
Synchronized typing affects every drone pane, including Ctrl-C and shell input;
the menu invokes takeoff sequentially and does not broadcast it through panes.
Existing tmux sessions retain their previous options until toggled or recreated.

## Results and cycle timing

Rebuild/recreate both central and agent images to collect new per-cycle timing;
record a new mission with the launcher. Each received `/mfgp/cycle_timing` packet
is written to the mission `.events.jsonl` file alongside trajectories,
observations, posterior arrays, proposals, commands, and central update status.
The recorder flushes each event to its file (not an fsync durability guarantee).
Recording is active during check/mission, not for the entire tmux session or
standalone takeoff. Retain both JSON files and the exact original scenario YAML.

Replace RUN below with your actual report name. Hardware recordings work with
the same commands using `output/hardware/hardware_mission_...json` and the
original hardware scenario.

```bash
.venv/bin/python -m docker.plot_readiness output/sitl/RUN.json --scenario docker/scenarios/sitl_three_drone_two_obstacles.yaml --output output/plots/RUN.png
.venv/bin/python -m docker.replay_sitl output/sitl/RUN.json --scenario docker/scenarios/sitl_three_drone_two_obstacles.yaml --output output/videos/RUN.mp4 --speed 4 --fps 10
.venv/bin/python -m docker.plot_cycle_timing output/sitl/RUN.json --output output/plots/RUN_timing.png
```

Video export requires FFmpeg. The timing command produces a PNG, a CSV of
received unique cycles, and JSON statistics grouped by vehicle/loop (mean,
p50/p95/p99/max durations and intervals, computation/interval overruns, callback
exceptions, session counts and missing sequences between observed records).
Older recordings without timing packets produce an explicit error; their
trajectory plots/videos and existing central update diagnostics remain usable.

Measured loops are planner, command, sampling, and central_tick. Durations use
a local monotonic performance clock; timestamps use ROS time for alignment.
Each process/timer instance has a fresh session ID and a cycle sequence starting
at zero. First-cycle interval is null. Computation is callback elapsed time,
including publications inside that callback, but excluding timing publication.
Early returns count as cycles; command timing exists only when command output
is enabled. `failed` means an exception escaped the callback, not that the
planner produced a proposal or the command gate allowed motion. Internally
handled errors remain in their existing status diagnostics.

The red plot line is the configured callback period, not a flight certification
limit. Even small scheduling jitter can count as interval overrun; use the
magnitude and distribution, not just the count. central_tick includes idle polls
and blocking model updates; existing status.update_timing retains the separate
model-update diagnostic. Sequence gaps expose missing received samples inside
a recorded session; they cannot establish losses before/after recording or
recover an unfinished callback. ROS delivery/file I/O and timing publication
add overhead, which is not yet benchmarked on hardware. These logs are
telemetry, not a lossless onboard flight recorder. Cross-host plot alignment
requires synchronized clocks; individual durations do not.

## Scenario editor (obstacles and density field)

A local browser page for placing circular obstacles and Gaussian density
components in the shared map frame, with live drone positions. Rebuild the
image first so it contains the editor. Then, with MULLET running and the drones
**landed**:

```bash
bash docker/run_sitl.sh editor            # opens http://127.0.0.1:8765/
# offline, without ROS or Docker:
.venv/bin/python -m docker.scenario_editor_server --no-ros \
  --base docker/scenarios/sitl_three_drone_two_obstacles.yaml --output-dir docker/scenarios
```

The map frame is the first scenario vehicle's local NED frame: North up, East
right, `center_m: [north, east]`. Drone markers combine that vehicle's local pose
with each drone's GPS offset, the same projection the preview uses. The editor
only subscribes to `/mullet/heartbeat`. It never sends commands, takeoff or
scenario changes.

Tools: `Select` (click/drag, Delete key), `+ Obstacle`, `+ Gaussian`; edit exact
values in the side panel. The field is recomputed by `build_scenario`. Save is
disabled while checks fail. This includes full deployment validation, obstacle
centres outside the geofenced map, and any ground drone within obstacle radius +
CBF clearance. Saving writes `docker/scenarios/<scenario_id>.yaml` and never
overwrites a file. Vehicles, estimator, control and timing are copied from the
base scenario.

Saving does not deploy. Point the profile's `scenario` at the new file (SITL:
`docker/field_hosts.sitl.json`). Then run `apply-scenario` from the operator menu
with all drones landed. That flow validates, confirms and recreates services
with motion disabled.

## Interactive browser replay

Export a completed recording to one self-contained HTML file:

```bash
.venv/bin/python -m docker.replay_web output/sitl/RUN.json --scenario docker/scenarios/sitl_three_drone_two_obstacles.yaml --output output/replays/RUN.html
```

Open the resulting HTML in Chrome, Firefox, or another modern browser. No web
server, ROS, internet connection, JavaScript build system or external assets
are needed. The exporter is Python; browser rendering uses embedded JavaScript.
The file embeds the recorded trajectories/fields and can be shared as a single
file; it therefore contains experiment data. Nothing is uploaded automatically.
Hardware runs use the same command with their hardware report/scenario paths.

Play, pause, stop/reset, drag the replay bar, change speed, or step backward and
forward between distinct recorded pose/field reception times. Space toggles
play/pause; arrow keys step when a form control is not focused. Ground truth, HIGH posterior mean and posterior variance appear in three
synchronized panels; trails can be toggled together. Truth and mean share a
red-toned scale spanning both fields across the entire recording. Variance uses
a separate teal scale. Ground truth is reconstructed from the hash-verified
scenario, not measured from hardware. Drone labels show pose age; the status shows field-packet
age. Aerial vehicles use triangles and ground roles use circles. Obstacles are
rendered from the hash-verified scenario.

This is a top-down north/east replay, not a reconstructed 3D flight. At any time
it displays only packets already received at that recorder time. Before a
vehicle's first pose it is hidden; before the first field the map is blank.
It holds the last available values without interpolating motion or rerunning
the GP. Trails connect recorded samples for readability. Seeking backward
restores earlier paths/fields. The full recorder interval includes preflight
and stopping; excerpts are labelled. The existing MissionReplay validation
checks scenario hashes, grids, numeric values, and report/event pairing.
Large recordings produce large HTML files and need browser memory proportional
to exported poses/fields; the exporter does not downsample them.

## Optional predicted rollout before a mission

After rebuilding/recreating the central and agent images, keep all drones
disarmed and landed in IDLE with valid local/global telemetry, or use the
existing airborne HOLD workflow. Takeoff is not required for preview. Select **preview** in the operator menu and enter
a horizon (up to 120 simulated seconds). This is optional: check/motion/mission
never require it and startup does not run it. The old command-only pane preview
has been renamed `layout`.

```bash
python3 docker/field_tmux.py --config docker/field_hosts.sitl.json preview
# Hardware: use docker/field_hosts.local.json instead.
```

The laptop tool container calls read-only snapshot services on the central and
agents. It captures retained/pending observations, sensor RNG state, common-frame
poses and aerial heat/coverage history. It requires matching scenario identities,
registration session and snapshots collected within five seconds. It then closes
its ROS node and performs the forecast in its own process, using cloned state.
It never publishes flight commands, renews mission leases or changes live models.
CPU competition with the central service is possible while computing; keep
the team stationary on the ground or in HOLD. There is no guaranteed preview runtime on a full 1,000-sample posterior.

Results use `sitl_preview_TIMESTAMP` under output/sitl or
`hardware_preview_TIMESTAMP` under output/hardware. Saved files include snapshot
JSON, predicted report/events, scenario JSON, HTML and a live-validity JSON.
Open the printed HTML path in a browser. Its prediction banner reports horizon,
computation duration, constraint/planner-warning count and completion-time live
position check. It is distinct from a recorded flight. Detailed warnings are in
the report's preview.warnings list.

The offline forecast can be regenerated without ROS from the saved snapshot:

```bash
.venv/bin/python -m docker.preview_rollout path/to/RUN.snapshot.json --horizon 30 --output output/previews/repeated.json
```

The simulator reuses the deployed GP, sensors, planners, speed limits, geofence
and optional ground CBF. It assumes instantaneous planar velocity tracking and
heading changes, fixed altitude, ideal communication and valid mission state.
Timer phases restart at the snapshot boundary; model computation consumes wall
time but does not delay simulated time. The snapshot is collected sequentially,
not an atomic distributed checkpoint. Refit must reproduce the captured posterior
before rollout proceeds. Sensor RNG is cloned, but actual future measurements
and the order of live sample requests can differ.

After computing, fresh snapshots check that the team remains in its allowed
ground/HOLD mode, keeps the same frame source/session, and has moved no more than
0.5 m. Ground comparisons reuse the original fixed geographic/local anchor. Failure marks the
preview stale; it does not command anything. This check is only at completion,
not a continuing authorization: regenerate if the vehicles/scenario change.
Posterior and planner history may evolve while hovering even if position checks
pass. Existing readiness/mission gates remain independent and unchanged. This
is a coverage-algorithm forecast, not a physical-flight or collision-clearance
validation; inter-vehicle avoidance is still absent.


### Pre-takeoff preview in SITL or hardware

Start MULLET and MFGP containers, leave all drones disarmed/landed in IDLE, then
select `preview`. Full flight-readiness `check` is not a prerequisite. Each
heartbeat must have fresh valid local position, valid latitude/longitude, valid
heading and no failsafe. Mixed ground/airborne teams and active missions are
rejected. No automatic arming or takeoff occurs.

For ground snapshots, the first scenario vehicle defines the reference: each
vehicle's WGS84 surface displacement from that reference is added to the
reference's local north/east position. This assumes aligned NED axes, as does
the live registry. It is a one-snapshot preview projection, not validated flight
registration. GPS accuracy affects starting-position accuracy; no stationarity
window or GPS-quality model is added. The derived offsets are never published
to live registration. Invalid/missing GPS prevents this mode rather than guessing
positions. Explicit surveyed-coordinate input is not implemented in this change.

When no GP posterior exists, the prediction starts with the configured GP prior
and uniform interest density for its zero mean. Empty aerial planner history
is initialized normally; existing retained data/history is reused when present.
The simulation assumes each drone has already reached its configured altitude
at the captured horizontal location, then simulates coverage. It does not model
the ascent. Browser/report labels identify PRE-TAKEOFF and COLD START where
applicable, and reports include assumed altitudes and missing planner history.
Rebuild/recreate central and all agents to use this updated snapshot protocol.

## Apply one laptop scenario to the team

Update the repository checkout on every host first (no image rebuild is needed
for this launcher feature). While every drone is landed, edit the scenario YAML
referenced by the laptop's saved `docker/deployment.local.json`, changing each
vehicle's `altitude_m` as needed. Select `apply-scenario` in the laptop menu, or:

```bash
python3 docker/field_tmux.py --config docker/field_hosts.local.json apply-scenario
```

The laptop file is the master. The tool reads each host's saved settings, stages
identical bytes beside its configured scenario file, and validates with that
host's existing Docker image without network access. It shows proposed vehicle
settings, per-drone changes and complete YAML diffs, then asks you to confirm
that all vehicles are landed before stopping/applying/recreating services.
The host list must contain exactly every drone in the proposed scenario.

Each host keeps its own scenario path, vehicle ID, role, domain, image, interface
source and base-image selection. Only the scenario contents and saved scenario
SHA-256 change. Before replacement, timestamped `.backup.*` copies of current
scenario/config files are saved beside them. All services stop before commits;
all new hashes and validation results must pass before any service restarts.
Services are force-recreated with motion disabled so bind mounts load the new
file. Run normal preflight checks afterward; startup does not take off.

Declining leaves active host files/services untouched; validated `.pending.*`
files remain available. There is no distributed transaction: a failure midway
through copying/committing can leave different files, with services stopped.
Fix the cause and rerun; do not resume motion on a partly updated team. A failure
while restarting can leave some services running, always with motion disabled.
Backups capture the current file bytes; they cannot recover an older laptop
scenario that you already overwrote before running this command. Archive run
scenarios before editing them.

For SITL, use the same action with `field_hosts.sitl.json`. All services already
share its configured YAML; the action validates it, shows the proposed altitudes,
asks for landed confirmation and force-recreates the existing services. It does
not copy hardware configs or reset saved settings. There is no automatic check
of physical landed state here: the operator confirmation is required.
