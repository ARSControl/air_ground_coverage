"""Print the final-value baseline comparison table (paper Table I).

Reads the evaluated four-method archive (proposed limited range, Rudolph-LR,
Rudolph full, Zhang) and the evaluated full-aerial-visibility run of the
proposed method, and prints, for each condition, the final coverage
effectiveness and locational cost (means over episodes with paired-bootstrap
95% confidence intervals) and t_0.7, the first time the mean coverage
effectiveness reaches 0.7. The bootstrap reuses the seed and resampling of
``evaluate_four_method_comparison`` so that the full-visibility row is paired
with the other four.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.comparison_io import (  # noqa: E402
    FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND,
    load_archive,
)

ROOT = Path("output/four_method_comparison_60s_deployment_retention")
LABELS = {
    "multifidelity_lr": ("Proposed", "10 m"),
    "egerstedt_lr": ("Rudolph [18]-LR", "10 m"),
    "egerstedt_full": ("Rudolph [18]", "full"),
    "zhang_full": ("Zhang [19]", "full"),
}
ORDER = ("multifidelity_lr", "multifidelity_full", "egerstedt_full", "egerstedt_lr", "zhang_full")
BOOTSTRAP_SEED = 20260809
THRESHOLD = 0.7


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--four-method", type=Path, default=ROOT / "evaluated.npz")
    parser.add_argument(
        "--full-visibility", type=Path, default=ROOT / "multifidelity_full" / "evaluated.npz"
    )
    return parser.parse_args()


def _ci(values: np.ndarray, indices: np.ndarray) -> tuple[float, float]:
    means = np.asarray(values, dtype=float)[indices].mean(axis=1)
    low, high = np.percentile(means, [2.5, 97.5])
    return float(low), float(high)


def _first_crossing(times: np.ndarray, coverage: np.ndarray) -> float | None:
    mean = np.asarray(coverage, dtype=float).mean(axis=0)
    above = np.flatnonzero(mean >= THRESHOLD)
    return float(times[above[0]]) if above.size else None


def main() -> int:
    args = parse_args()
    metadata, four = load_archive(
        args.four_method, expected_kind=FOUR_METHOD_COMPARISON_EVALUATED_ARCHIVE_KIND
    )
    with np.load(args.full_visibility, allow_pickle=False) as archive:
        full = {key: archive[key] for key in archive.files}
    if not np.array_equal(four["seeds"], full["seeds"]):
        raise SystemExit("error: the two archives do not share the same episodes")

    episodes = four["seeds"].size
    rng = np.random.default_rng(BOOTSTRAP_SEED)
    indices = rng.integers(0, episodes, size=(int(metadata["bootstrap_samples"]), episodes))

    rows = {}
    for index, name in enumerate(four["method_names"]):
        rows[str(name)] = (
            *LABELS[str(name)],
            four["coverage"][index],
            four["locational_cost"][index],
            four["state_times"],
        )
    rows["multifidelity_full"] = (
        "Proposed", "full", full["coverage"], full["locational_cost"], full["state_times"],
    )

    print(f"{'Method':<18}{'R_a':<7}{'E (final)':<24}{'L (final)':<26}t_0.7 [s]")
    for key in ORDER:
        label, aerial, coverage, cost, times = rows[key]
        final_e, final_l = coverage[:, -1], cost[:, -1]
        e_low, e_high = _ci(final_e, indices)
        l_low, l_high = _ci(final_l, indices)
        crossing = _first_crossing(times, coverage)
        print(
            f"{label:<18}{aerial:<7}"
            f"{final_e.mean():.2f} [{e_low:.2f}, {e_high:.2f}]{'':<6}"
            f"{final_l.mean():.1f} [{l_low:.1f}, {l_high:.1f}]{'':<6}"
            f"{'--' if crossing is None else f'{crossing:.1f}'}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
