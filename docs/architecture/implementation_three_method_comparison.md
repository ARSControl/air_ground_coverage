# Paired three-method baseline comparison

## Scope

The comparison fixes ten robots at A3/G7 and runs three independent methods:

1. the decentralized-HEDAC central multi-fidelity method;
2. the Egerstedt literature baseline;
3. the Zhang distributed air-ground baseline.

The proposed method creates the paired scenario archive. Both baselines consume
that archive and must reproduce its scenario fingerprint. They do not import or
call the proposed controller or estimator.

## Scenario contract

`configs/baseline_comparison_a3_g7.yaml` declares 30 seeds, 300 steps at 0.1 s,
an obstacle-free 50-by-50 domain, common corner initialization, three aerial
robots, seven ground robots, omnidirectional ground footprints, and a fixed
active GP retention budget of 400 split 120/280 between LOW and HIGH data.

The paired arrays include seeds, physical state times, query points and
quadrature weights, HIGH truth and probability density, free mask, map, initial
states, and sensing ranges. A SHA-256 scenario fingerprint prevents accidental
method-specific changes.

## Zhang mission clock

The paired Zhang adapter maps the physical square affinely to a 3-by-3
controller coordinate system so the paper gains retain their declared units.
Positions and sensing ranges are mapped back to the common physical domain for
archiving and evaluation.

Algorithm 1 aerial deployment begins at mission time zero. Ground robots remain
exactly stationary during this phase. Once the maximum geometric-centroid error
falls below the configured sub-grid tolerance, target-load and target-mass
consensus executes without advancing simulated time. Its wall-clock duration is
included in the transition step. Algorithm 2 receives only the time remaining
before the shared 30-second deadline. If deployment does not finish, the ground
team never moves and the episode is evaluated as saved.

The archive stores the phase at every state, transition time, deployment step
count, theorem-compliant realized consensus gain, target loads and masses, cell
loads and masses, and controller/consensus/total wall timings.

## Zhang-LR stress-test variant

`configs/zhang_lr_comparison.yaml` opts into a finite-aerial-range extension
without changing the original full-cell Zhang configuration. It reuses the
physical aerial sensing range in the proposed scenario archive, maps it into
the 3-by-3 Zhang controller coordinates, and restricts LOW-field cell masses
and aerial boundary information to each power-cell/sensing-disk intersection.
Algorithm 1 geometric deployment and every ground-side equation remain
unchanged.

Every state stores the quadrature-area fraction of each complete power cell
inside its aerial sensing disk. The archive and plots identify this condition
as `zhang_lr`/`Zhang-LR` and mark it as a non-paper-faithful stress-test
extension. Omitting `algorithm.aerial_sensing_mode`, or selecting `full_cell`,
preserves the original baseline exactly.

## Common evaluation

`evaluation/evaluate_three_method_comparison.py` computes, from saved outputs:

- visible hidden-truth probability mass;
- footprint-normalized coverage;
- nearest-ground locational cost;
- accumulated ground and aerial travel;
- complete controller-step wall runtime;
- final and trapezoidal time-average metrics;
- deterministic paired-bootstrap 95% confidence intervals and paired coverage
  differences relative to the proposed method.

Reconstruction and calibration metrics remain available only for the proposed
method. Neither literature baseline is assigned a fabricated posterior.

## Direct Zhang variant diagnostic

`evaluation/run_zhang_variant_comparison.py` isolates the effect of the aerial
range assumption. It creates one proposed-method scenario archive, then passes
that same immutable archive to the standard full-cell Zhang configuration and
the finite-range Zhang-LR configuration. Scenario fingerprints and every
scenario-contract array must match exactly before evaluation continues.

`evaluation/evaluate_zhang_variant_comparison.py` saves per-robot aerial and
ground position differences, first-divergence times, power-cell support,
target masses and loads, ground coverage, locational cost, and class-specific
travel. `evaluation/plot_zhang_variant_comparison.py` renders these diagnostics
beside both trajectory sets. This is a paired implementation diagnostic, not a
claim that Zhang-LR is part of the original paper.

## Orchestration and outputs

`evaluation/run_baseline_comparison_pipeline.py` calls the three runners in
sequence, evaluates the three raw archives offline, and generates a common
metrics figure and a three-panel trajectory figure. `--reuse-raw` reruns only
evaluation and plotting, but requires all three independent raw archives.

The separate direct runner writes `scenario/raw.npz`, `standard/raw.npz`,
`lr/raw.npz`, `evaluated.npz`, and `comparison.png` below
`output/zhang_variant_comparison/` by default.

## Final four-condition comparison

`evaluation/run_four_method_comparison_pipeline.py` preserves the scenario's
limited aerial range 10 and runs four paired conditions:

1. proposed central multi-fidelity estimation with decentralized aerial HEDAC,
   using limited observations;
2. Egerstedt-LR using the same aerial range 10;
3. Egerstedt full-range using effective aerial radius 75;
4. standard Zhang using complete LOW-field power cells.

The Egerstedt runner stores the immutable `aerial_sensing_range` scenario array
unchanged in both archives. Its new `effective_aerial_sensing_range` records the
controller radius, while metadata records whether it was overridden and whether
it covers the query-domain diagonal. This lets both variants reproduce the same
SHA-256 scenario fingerprint. Both remain oracle-truth baselines.

`evaluation/evaluate_four_method_comparison.py` rejects any mismatch in the
complete scenario contract, requires the limited Egerstedt condition to use the
scenario radius, requires the full-range condition to cover the complete
domain, and requires standard `full_cell` Zhang. It computes only the common
ground-footprint-normalized coverage and nearest-ground locational cost,
including final, time-average, and paired-bootstrap confidence intervals.

`evaluation/plot_four_method_comparison.py` renders a single one-by-two figure:
coverage on the left and locational cost on the right. It creates no trajectory,
runtime, travel, reconstruction, or phase panel. The existing three-method and
Zhang diagnostic pipelines remain available and unchanged.

Supplying optional zero-based `--episode N` additionally calls
`evaluation/plot_four_method_trajectories.py` on the four already saved raw
archives. The plotter revalidates every scenario array and fingerprint, uses one
common hidden-truth color scale, and writes a two-by-two figure with aerial and
ground paths, initial/final states, limited aerial disks, and final ground
footprints. Full-range Egerstedt and full-cell Zhang are identified in their
panel titles. Omitting `--episode` leaves this diagnostic absent, and
`--reuse-raw --episode N` creates it without rerunning a simulation.
