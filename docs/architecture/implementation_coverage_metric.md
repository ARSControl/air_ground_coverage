# Coverage Evaluation Metric Architecture

- Status: **implemented**
- Scope: evaluation-only post-processing of saved simulation results
- Target-architecture deviation: **none**

## Replaced evaluation flow

```mermaid
flowchart LR
    RAW[Saved truth density and ground states]
    MASK[Actual union of sensing sectors]
    MASS[Covered probability mass]
    PLOT[Ablation coverage panel]

    RAW --> MASK --> MASS --> PLOT
```

The current score is the raw probability mass inside the instantaneous union
of ground sensing sectors. Its magnitude is constrained by the small sensing
area and therefore does not directly express how effectively that capacity is
placed over the target field.

## Implemented evaluation flow

```mermaid
flowchart LR
    RAW[Saved truth density, free mask, and ground states]
    GEOM[Robot count, FOV, and sensing range]
    BUDGET[Nominal combined footprint-area budget]
    ORACLE[Densest free-space mass under area budget]
    MASK[Actual union of sensing sectors]
    MASS[Raw covered probability mass]
    SCORE[Footprint-normalized coverage effectiveness]
    ARCHIVE[Evaluated archive: raw mass and normalized score]
    PLOT[Ablation coverage panel]

    RAW --> ORACLE
    GEOM --> BUDGET --> ORACLE
    RAW --> MASK --> MASS
    ORACLE --> SCORE
    MASS --> SCORE --> ARCHIVE --> PLOT
```

This remains outside production GP, robot, controller, and simulation-loop
code. The approved multi-fidelity target architecture is unchanged.
