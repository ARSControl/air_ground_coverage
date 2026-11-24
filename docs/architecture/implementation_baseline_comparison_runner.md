# Baseline-Comparison Runner Architecture

- Status: **implemented**
- Scope: offline evaluation entry point only
- Target-architecture deviation: **none**

## Current state

```mermaid
flowchart LR
    E[evaluation/egerstedt.py]
    OWN[Internally generated truth and initial positions]
    DEMO[Interactive demonstration plot]

    E --> OWN --> DEMO
```

The literature-baseline demonstration has no shared scenario or result-archive
contract. The production multi-fidelity simulation is currently exercised by
the example and ablation entry points.

## Implemented comparison-runner flow

```mermaid
flowchart LR
    CFG[Resolved multi-fidelity YAML]
    SEED[Predeclared episode seed]
    SIM[Production CoupledSimulation]
    RAW[Versioned raw comparison archive]
    SCENARIO[Truth, map, initial states, sensor geometry]
    METHOD[Trajectories, posterior history, timing]
    BASELINE[Future baseline adapter consumes saved scenario]
    EVAL[Separate common metric evaluation]

    CFG --> SIM
    SEED --> SIM
    SIM --> SCENARIO --> RAW
    SIM --> METHOD --> RAW
    RAW --> BASELINE
    RAW --> EVAL
```

The runner owns no GP or controller mathematics. It instantiates the existing
production simulation, records its outputs, and does not compute comparison
metrics during simulation.

## Implemented separate Egerstedt runner extension

```mermaid
flowchart LR
    MRAW[Multi-fidelity raw scenario archive]
    CHECK[Validate convex obstacle-free assumptions]
    BASE[evaluation/egerstedt.py control functions]
    BRAW[Egerstedt raw result archive]
    MFOLDER[output/baseline_comparison/multifidelity]
    BFOLDER[output/baseline_comparison/egerstedt]

    MRAW --> CHECK --> BASE --> BRAW
    MRAW --> MFOLDER
    BRAW --> BFOLDER
```

The Egerstedt runner remains algorithmically separate: it consumes only saved
scenario arrays and calls only the baseline functions. A shared scenario
fingerprint will prove that the two method folders refer to identical truth,
map, seeds, and initial positions.

## Implemented separate trajectory-plot outputs

```mermaid
flowchart LR
    MRAW[Multi-fidelity raw archive]
    BRAW[Egerstedt raw archive]
    VERIFY[Verify scenario fingerprint and episode]
    STYLE[Shared truth scale, axes, and canvas]
    MPLOT[multifidelity/trajectories_episode_NNN.png]
    BPLOT[egerstedt/trajectories_episode_NNN.png]

    MRAW --> VERIFY
    BRAW --> VERIFY
    VERIFY --> STYLE
    STYLE --> MPLOT
    STYLE --> BPLOT
```

The plots are intentionally separate files, but their visual comparison
contract is shared. Each uses the same hidden truth as the background and adds
only the selected method's trajectories, endpoints, and final ground sensing
footprints.

## Implemented common-metric evaluator

```mermaid
flowchart LR
    MRAW[Multi-fidelity raw archive]
    BRAW[Egerstedt raw archive]
    VERIFY[Verify scenario fingerprints and paired arrays]
    FOOTPRINT[Reconstruct actual ground footprint unions]
    ORACLE[Compute method-specific equal-area truth oracle]
    METRICS[Coverage series, final and time average]
    RUNTIME[Total-step runtime statistics]
    EVAL[baseline_comparison/evaluated.npz]
    PLOTTER[Standalone metric plotter]
    PLOT[baseline_comparison/coverage_metrics.png]

    MRAW --> VERIFY
    BRAW --> VERIFY
    VERIFY --> FOOTPRINT --> METRICS --> EVAL
    VERIFY --> ORACLE --> METRICS
    MRAW --> RUNTIME --> EVAL
    BRAW --> RUNTIME
    EVAL --> PLOTTER --> PLOT
```

The evaluator is offline and imports no controller or estimator code. It uses
the shared hidden truth and integration grid, while retaining each method's
saved ground footprint geometry. It stores both raw visible probability mass
and footprint-normalized effectiveness, so the baseline's omnidirectional disk
is not silently treated as having the same area as the proposed method's
possibly directional sector. Only total step duration is compared because the
two methods expose different internal timing phases.

The evaluator command invokes the standalone plotter after successfully saving
the archive. The plotter reads only the evaluated archive and writes coverage
histories, visible mass and oracle references, episode summaries, and complete
step-runtime distributions. `--no-plot` retains an archive-only workflow, and
the plotting module can also be executed independently to redraw an existing
archive without rerunning either method or recomputing its metrics.

This implements the metric-evaluation node already present in the approved
comparison flow. It does not change the approved target architecture and
introduces no controller feedback or runtime dependency.
