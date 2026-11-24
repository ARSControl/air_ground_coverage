"""Deterministic tests for multi-fidelity reconstruction metrics."""

from __future__ import annotations

import numpy as np

from evaluation.multifidelity_metrics import negative_log_predictive_density


def test_nlpd_matches_weighted_marginal_gaussian_definition() -> None:
    truth = np.array([0.0, 2.0])
    mean = np.array([0.0, 1.0])
    variance = np.array([1.0, 0.25])
    weights = np.array([1.0, 3.0])
    pointwise = 0.5 * np.log(2.0 * np.pi * variance) + 0.5 * (
        (truth - mean) ** 2 / variance
    )

    result = negative_log_predictive_density(truth, mean, variance, weights)

    assert result == np.average(pointwise, weights=weights)


def test_nlpd_penalizes_confidently_wrong_and_excessively_diffuse_predictions() -> None:
    truth = np.array([1.0])
    mean = np.array([0.0])
    weights = np.array([1.0])

    overconfident = negative_log_predictive_density(
        truth, mean, np.array([1.0e-4]), weights
    )
    calibrated = negative_log_predictive_density(
        truth, mean, np.array([1.0]), weights
    )
    diffuse = negative_log_predictive_density(
        truth, mean, np.array([100.0]), weights
    )

    assert calibrated < overconfident
    assert calibrated < diffuse


def test_nlpd_variance_floor_keeps_zero_variance_finite() -> None:
    result = negative_log_predictive_density(
        np.array([0.0]),
        np.array([0.0]),
        np.array([0.0]),
        np.array([1.0]),
        variance_floor=1.0e-9,
    )

    assert np.isfinite(result)
