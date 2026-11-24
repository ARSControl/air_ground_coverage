# Standalone Zhang baseline implementation

## Scope

This implementation reproduces the distributed hierarchical coverage method in
Zhang et al., *Distributed Coverage Control for Air--Ground Robot Systems With
Heterogeneous Sensing Capabilities* (IEEE T-ASE, 2026). It is intentionally a
standalone literature baseline:

- it is not a mode of `CoupledSimulation`;
- it does not instantiate the legacy or multi-fidelity GP;
- it uses the paper's obstacle-free rectangular domain and first-order point
  dynamics;
- distributed messages are deterministic local state exchanges in one Python
  process, with no networking or concurrency.

## Components

- `evaluation/zhang.py` contains the field, power-diagram geometry, Algorithm 1
  consensus, Algorithm 2 controllers, and numerical integration.
- `evaluation/run_zhang_baseline.py` performs the declared Cartesian product of
  team compositions and ground sensing ranges and saves raw arrays only.
- `evaluation/plot_zhang_baseline.py` renders trajectories, locational-cost
  histories, final-cost sweeps, and ground travel.
- `configs/zhang_baseline.yaml` is the publication-scale configuration;
  `configs/zhang_baseline_smoke.yaml` is the deterministic test protocol.

## Experiment choice

The default holds the paper's A5/G14 team fixed and sweeps ground sensing range.
This isolates the limitation addressed by the method and mirrors the sensing
radius study in the paper. Composition entries are also supported, provided
each satisfies the paper assumptions `aerial > 1` and `ground > aerial`. When
both lists have multiple entries, the runner executes their Cartesian product.

Initial position streams are nested within an episode: aerial and ground
positions are generated independently for the maximum requested counts, and a
condition takes the required prefix. This prevents changes in one class count
from regenerating every initial state. Algorithm tie-breaking also uses one
seeded stream per episode and composition, reset identically for each sensing
range. Thus the sensing-radius conditions share their deployment, target-load
allocation, and random choices until their different closed-loop states cause
the algorithms to request different choices.

The full 61-by-61 grid has spacing 0.05. Its deployment tolerance is 0.01:
smaller than one grid cell, but not the original 0.001 value that caused some
raster-centroid trajectories to reach the step cap in a sub-grid limit cycle.
All ten configured publication seeds settle under the resolved tolerance.

## Archive contract

The raw archive stores:

- quantized LOW and HIGH paper fields and trapezoidal quadrature weights;
- deployment and Algorithm 2 aerial positions;
- ground positions and supervising aerial-cell assignments;
- power weights, cell masses, cell loads, and target allocations;
- complete Algorithm 1 load and ratio histories;
- locational cost, accumulated ground travel, transfer counts, and per-step
  wall time.

Variable team sizes are padded to the maximum configured class count. Floating
arrays use `NaN`; integer labels and loads use `-1` outside the active prefix.

## Deliberate limitations

This milestone does not compare the archive against the multifidelity method or
Egerstedt runner. It also does not add obstacle avoidance, Dubins/unicycle
dynamics, a posterior estimate, or reconstruction metrics. Those changes would
be adaptations rather than a faithful implementation of the cited method.
