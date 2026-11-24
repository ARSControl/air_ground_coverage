"""Cut a paired comparison raw archive to its first ``duration`` seconds.

Arrays with a per-episode time axis (``states`` or ``states - 1`` entries along
axis 1) are cut to the prefix; every other array is copied unchanged. The
scenario fingerprint is recomputed, so the result pairs with a proposed-method
archive of the shorter duration. Truncation equals a shorter run only for
methods whose actions up to ``duration`` do not depend on the total horizon.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.comparison_io import (  # noqa: E402
    EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
    ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    load_archive,
    save_archive,
    scenario_fingerprint,
)


def truncate_comparison_archive(
    source: str | Path,
    destination: str | Path,
    *,
    duration: float,
    expected_kind: str,
) -> Path:
    metadata, arrays = load_archive(source, expected_kind=expected_kind)
    times = arrays["state_times"]
    if duration > times[-1] - times[0] + 1e-9:
        raise ValueError("duration exceeds the archived mission time")
    matches = np.flatnonzero(np.isclose(times - times[0], duration, atol=1e-9))
    if matches.size != 1:
        raise ValueError("duration must coincide with an archived state time")
    states = int(matches[0]) + 1
    episodes = arrays["seeds"].size
    full_states = times.size
    short: dict[str, np.ndarray] = {}
    for name, values in arrays.items():
        if name == "state_times":
            short[name] = values[:states]
        elif values.ndim >= 2 and values.shape[0] == episodes:
            if values.shape[1] == full_states:
                short[name] = values[:, :states]
            elif values.shape[1] == full_states - 1:
                short[name] = values[:, : states - 1]
            else:
                short[name] = values
        else:
            short[name] = values
    document = dict(metadata)
    document.pop("archive_kind", None)
    document.pop("schema_version", None)
    document["truncated_from"] = dict(
        source=str(source),
        num_steps=metadata.get("num_steps"),
        scenario_fingerprint=metadata.get("scenario_fingerprint"),
    )
    document["num_steps"] = states - 1
    if "scenario_fingerprint" in metadata:
        document["scenario_fingerprint"] = scenario_fingerprint(short)
    return save_archive(destination, kind=expected_kind, metadata=document, arrays=short)


KINDS = dict(
    egerstedt=EGERSTEDT_COMPARISON_RAW_ARCHIVE_KIND,
    zhang=ZHANG_COMPARISON_RAW_ARCHIVE_KIND,
    multifidelity=MULTIFIDELITY_COMPARISON_RAW_ARCHIVE_KIND,
)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--kind", choices=sorted(KINDS), required=True)
    arguments = parser.parse_args()
    print(
        truncate_comparison_archive(
            arguments.source,
            arguments.destination,
            duration=arguments.duration,
            expected_kind=KINDS[arguments.kind],
        )
    )


if __name__ == "__main__":
    main()
