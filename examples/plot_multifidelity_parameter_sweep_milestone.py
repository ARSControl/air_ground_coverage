"""Regenerate one deterministic proposed-method parameter-sweep visual."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.multifidelity_parameter_sweep import plot_parameter_factor  # noqa: E402


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path("output/multifidelity_parameter_sweep_smoke/manifest.json"),
    )
    parser.add_argument("--factor", default="sensing_range")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("docs/assets/multifidelity_parameter_sweep_milestone.png"),
    )
    parser.add_argument("--bootstrap-samples", type=int, default=1000)
    return parser.parse_args()


def main() -> None:
    arguments = parse_args()
    with arguments.manifest.open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    conditions = [
        item for item in manifest["conditions"] if item["factor"] == arguments.factor
    ]
    if not conditions:
        raise ValueError(f"manifest contains no factor {arguments.factor!r}")
    output = plot_parameter_factor(
        arguments.factor,
        conditions,
        arguments.manifest.parent,
        arguments.output,
        bootstrap_samples=arguments.bootstrap_samples,
    )
    print(output)


if __name__ == "__main__":
    main()
