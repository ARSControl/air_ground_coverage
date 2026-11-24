#!/usr/bin/env python3
"""Create combined metric summaries from a completed parameter sweep."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.multifidelity_parameter_sweep import (  # noqa: E402
    plot_parameter_grouped_effects,
    plot_parameter_joint_effects,
    plot_parameter_metric_effects,
    plot_parameter_metric_overview,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--metric", default="final_kl")
    parser.add_argument("--joint-effects", action="store_true",
                        help="Plot coverage and KL with shared parameter rows")
    parser.add_argument("--horizontal", action="store_true", help="Swap joint-effect axes; save separate horizontal files")
    parser.add_argument("--grouped-effects", action="store_true",
                        help="Stacked coverage/KL panels over factor-grouped levels")
    parser.add_argument("--wide", action="store_true",
                        help="Double-column width for --grouped-effects")
    parser.add_argument("--label-scale", type=float, default=1.0,
                        help="Font-size multiplier for --grouped-effects")
    parser.add_argument(
        "--exclude", nargs="+", default=[], metavar="FACTOR:LABEL",
        help="omit these non-reference conditions from the joint-effects figure only",
    )
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--bootstrap-samples", type=int, default=2000)
    return parser.parse_args()


def main() -> None:
    arguments = parse_args()
    with arguments.manifest.open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    root = arguments.manifest.parent
    output = arguments.output_dir or root / "plots"
    if arguments.grouped_effects:
        destination = output / "all_parameters__coverage_kl__grouped_effects.png"
        if arguments.wide:
            destination = destination.with_stem(destination.stem + "__wide")
        for path in (destination, destination.with_suffix(".pdf")):
            plot_parameter_grouped_effects(
                manifest["conditions"], root, path,
                bootstrap_samples=arguments.bootstrap_samples,
                exclude=arguments.exclude, wide=arguments.wide,
                label_scale=arguments.label_scale,
            )
            print(f"grouped_effects={path}")
        return
    if arguments.joint_effects:
        destination = output / "all_parameters__coverage_kl__paired_effects.png"
        if arguments.horizontal:
            destination = destination.with_stem(destination.stem + "__horizontal")
        for path in (destination, destination.with_suffix(".pdf")):
            plot_parameter_joint_effects(
                manifest["conditions"], root, path,
                bootstrap_samples=arguments.bootstrap_samples, horizontal=arguments.horizontal,
                exclude=arguments.exclude,
            )
            print(f"joint_effects={path}")
        return
    safe_metric = arguments.metric.replace("/", "_").replace("\\", "_")
    overview = plot_parameter_metric_overview(
        manifest["conditions"],
        root,
        output / f"all_parameters__{safe_metric}.png",
        metric=arguments.metric,
        bootstrap_samples=arguments.bootstrap_samples,
    )
    effects = plot_parameter_metric_effects(
        manifest["conditions"],
        root,
        output / f"all_parameters__{safe_metric}__paired_effects.png",
        metric=arguments.metric,
        bootstrap_samples=arguments.bootstrap_samples,
    )
    print(f"overview={overview}")
    print(f"effects={effects}")


if __name__ == "__main__":
    main()
