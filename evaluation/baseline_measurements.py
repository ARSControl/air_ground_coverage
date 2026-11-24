"""Additive measurement noise for the Rudolph and Zhang baselines.

The legacy baselines read noise-free ground-truth fields.  In ``noisy`` mode they
read the *same* fields with additive Gaussian noise whose variance equals the
proposed method's per-fidelity observation noise, redrawn at the proposed
method's sensing period.  The baselines' algorithms, fields and information
structure are otherwise unchanged; no estimator is added.  This module contains
no robot dynamics, controller or plotting code.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping

import numpy as np

MEASUREMENT_MODELS = ("oracle", "noisy")
SEED_OFFSET = 70000


@dataclass(frozen=True)
class BaselineMeasurementSettings:
    """Noise level and refresh period for each fidelity."""

    low_noise_variance: float
    high_noise_variance: float
    low_sensor_period: float
    high_sensor_period: float

    def __post_init__(self) -> None:
        for name in ("low_noise_variance", "high_noise_variance"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and nonnegative")
        for name in ("low_sensor_period", "high_sensor_period"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")

    def as_metadata(self) -> dict[str, float]:
        return {name: float(getattr(self, name)) for name in self.__dataclass_fields__}


def settings_from_resolved_configs(
    aerial_config: Mapping[str, Any],
) -> BaselineMeasurementSettings:
    """Read the proposed method's noise levels and sensing periods."""
    fidelity = aerial_config["multifidelity"]
    return BaselineMeasurementSettings(
        low_noise_variance=float(fidelity["low_noise_variance"]),
        high_noise_variance=float(fidelity["high_noise_variance"]),
        low_sensor_period=float(fidelity["aerial_sensor_period"]),
        high_sensor_period=float(fidelity["ground_sensor_period"]),
    )


def sensing_due(step: int, dt: float, period: float) -> bool:
    """True on steps where a sensor with the given period fires (including 0)."""
    every = max(1, int(round(period / dt)))
    return step % every == 0


class NoisyFieldMeasurement:
    """Per-episode noisy readings of the true LOW and HIGH fields.

    ``low``/``high`` return ``max(field + eps, 0)`` with ``eps ~ N(0, sigma^2)``
    drawn independently per grid cell.  A fresh draw is made on steps where the
    sensor fires; between events the previous reading is held.  Clipping at zero
    keeps the result a valid (nonnegative) density, and slightly raises the mean
    of near-zero cells.
    """

    def __init__(
        self,
        settings: BaselineMeasurementSettings,
        *,
        seed: int,
        dt: float,
    ) -> None:
        self.settings = settings
        self._dt = float(dt)
        low_sequence, high_sequence = np.random.SeedSequence(
            [int(seed), SEED_OFFSET]
        ).spawn(2)
        self._rng = {
            "low": np.random.default_rng(low_sequence),
            "high": np.random.default_rng(high_sequence),
        }
        self._held: dict[str, np.ndarray | None] = {"low": None, "high": None}

    def low(self, field: np.ndarray, step: int) -> np.ndarray:
        return self._read(
            "low", field, step, self.settings.low_noise_variance,
            self.settings.low_sensor_period,
        )

    def high(self, field: np.ndarray, step: int) -> np.ndarray:
        return self._read(
            "high", field, step, self.settings.high_noise_variance,
            self.settings.high_sensor_period,
        )

    def _read(
        self, key: str, field: np.ndarray, step: int, variance: float, period: float
    ) -> np.ndarray:
        field = np.asarray(field, dtype=float)
        held = self._held[key]
        if held is None or sensing_due(step, self._dt, period):
            noise = self._rng[key].normal(0.0, math.sqrt(variance), size=field.shape)
            held = np.maximum(field + noise, 0.0)
            self._held[key] = held
        return held
